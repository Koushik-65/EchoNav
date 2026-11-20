"""Compile selected production functions against simulated GPIO/time for regression tests."""
from pathlib import Path
import re
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / "EchoNav/EchoNav.ino").read_text()

def function(name):
    match = re.search(r"^(?:void|bool|Alert) (?:ARDUINO_ISR_ATTR )?" + name + r"\([^;]*?\) \{", source, re.M)
    if not match:
        raise AssertionError(name)
    start = match.start()
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]

prelude = r"""
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <deque>
#include <iostream>
using std::max;
using std::min;
struct VL53L1X {};
using ledc_mode_t = int;
using ledc_channel_t = int;
constexpr int LEDC_LOW_SPEED_MODE=0;
constexpr int LEDC_CHANNEL_2=2, LEDC_CHANNEL_3=3, LEDC_CHANNEL_4=4;
constexpr int ESP_OK=0, HIGH=1, LOW=0;
#define ARDUINO_ISR_ATTR
#define portMUX_INITIALIZER_UNLOCKED 0
using portMUX_TYPE=int;
void portENTER_CRITICAL(int*) {}
void portEXIT_CRITICAL(int*) {}
void portENTER_CRITICAL_ISR(int*) {}
void portEXIT_CRITICAL_ISR(int*) {}
uint32_t clockMs=0, clockUs=0;
uint32_t millis(){return clockMs;}
uint32_t micros(){return clockUs;}
int echoLevel=0;
int digitalRead(int){return echoLevel;}
void digitalWrite(int,int){}
void delayMicroseconds(int){}
int mockDuty[5]={};
bool pwmFailure=false;
int ledc_set_duty(int,int ch,uint32_t value) {
    if(pwmFailure) return -1;
    mockDuty[ch]=value;
    return ESP_OK;
}
int ledc_update_duty(int,int){return ESP_OK;}
int ledc_stop(int,int ch,int){mockDuty[ch]=0;return ESP_OK;}
struct Console {
    std::deque<int> input;
    bool available(){return !input.empty();}
    int read(){int c=input.front();input.pop_front();return c;}
    void println(const char*){}
    template<typename... T> void printf(const char*,T...){}
} Serial;
"""

body = source[source.index("constexpr int TRIG"):source.index("bool startTimer(")]
names = ["duty", "stopMotors", "writeMotors", "aim", "updateServo",
         "record", "active", "fresh", "sideAlert", "echoEdge",
         "finishSonar", "updateSonar", "updateHaptics", "handleCommands"]
production = "\n".join(function(name) for name in names)
checks = r"""
int main() {
    Range r;
    assert(!fresh(r,0));
    assert(sideAlert(LEFT,0)==UNKNOWN);
    record(r,900,10); assert(r.alert==QUIET);
    record(r,900,20); assert(r.alert==WARN);
    record(r,450,30); assert(r.alert==URGENT);
    record(r,550,40); record(r,550,50); assert(r.alert==URGENT);
    record(r,650,60); record(r,650,70); assert(r.alert==WARN);
    record(r,1300,80); assert(r.alert==WARN);
    record(r,1300,90); assert(r.alert==QUIET);
    record(r,300,100);
    record(r,0,110);
    assert(!fresh(r,110) && active(r,110)==URGENT);
    assert(active(r,2701)==QUIET);
    record(r,900,2701); assert(r.alert==QUIET);
    record(r,0,2710); record(r,900,2720); assert(r.alert==QUIET);
    record(r,900,2730); assert(r.alert==WARN);

    frontTof.maxAge=500;
    record(frontTof,400,100);
    assert(sideAlert(LEFT,100)==URGENT);
    assert(sideAlert(LEFT,601)==UNKNOWN);
    record(frontTof,1500,602);
    record(sonar[LEFT],1500,602);
    assert(sideAlert(LEFT,602)==QUIET);
    assert(sideAlert(RIGHT,602)==UNKNOWN);

    Range wrap;
    record(wrap,400,UINT32_MAX-100);
    assert(active(wrap,50)==URGENT);
    assert(active(wrap,3000)==QUIET);

    servoReady=true;
    clockMs=1000;
    aim(LEFT);
    int previous=currentServoUs;
    for(clockMs=1020;clockMs<=1400;clockMs+=20) {
        updateServo(clockMs);
        assert(currentServoUs<=previous);
        assert(previous-currentServoUs<=20);
        previous=currentServoUs;
    }
    assert(!moving && currentServoUs==1250 && movedAt==1400);

    currentServoUs=1500;
    clockMs=1500; clockUs=1500000;
    updateSonar(clockMs);
    assert(pingPending && echoArmed);
    echoLevel=1; clockUs+=100; echoEdge();
    echoLevel=0; clockUs+=2000; echoEdge();
    updateSonar(clockMs);
    assert(!pingPending && sonar[CENTER].mm==343);
    assert(moving);

    moving=false; movedAt=2000;
    clockMs=2100; clockUs=2100000;
    updateSonar(clockMs);
    clockUs+=27001;
    updateSonar(clockMs);
    assert(!pingPending && !echoArmed && sonar[LEFT].mm==0);

    motorsReady=true;
    Serial.input={'1'};
    clockMs=3000;
    handleCommands(); updateHaptics(clockMs);
    assert(mockDuty[2]==180 && mockDuty[3]==0 && !motorsArmed);
    Serial.input={'2'}; handleCommands();
    assert(testMotor==0);
    updateHaptics(3499); assert(mockDuty[2]==180);
    updateHaptics(3500); assert(mockDuty[2]==0 && testMotor==-1);
    Serial.input={'2'};
    clockMs=4000; handleCommands(); updateHaptics(clockMs);
    assert(mockDuty[3]==180 && mockDuty[2]==0);
    Serial.input={'X'}; handleCommands();
    assert(mockDuty[3]==0 && testMotor==-1 && !motorsArmed);
    Serial.input={'M'}; handleCommands();
    assert(motorsArmed);

    // UNKNOWN stays honest, but notification occurs only once per enable.
    for(auto &range:sonar) range=Range{};
    frontTof=Range{};
    updateHaptics(5000);
    assert(mockDuty[2]==0 && mockDuty[3]==0);
    updateHaptics(5999); assert(mockDuty[2]==0);
    updateHaptics(6000); assert(mockDuty[2]==180 && mockDuty[3]==180);
    updateHaptics(6080); assert(mockDuty[2]==0);
    updateHaptics(6160); assert(mockDuty[2]==180);
    updateHaptics(6240); assert(mockDuty[2]==0);
    updateHaptics(10000); assert(mockDuty[2]==0 && mockDuty[3]==0);
    assert(sideAlert(LEFT,10000)==UNKNOWN);
    record(frontTof,1500,10010); record(sonar[LEFT],1500,10010);
    updateHaptics(10010); assert(sideAlert(LEFT,10010)==QUIET);
    updateHaptics(14000); updateHaptics(15000);
    assert(mockDuty[2]==0); // Returning UNKNOWN must not repeat the notice.
    record(frontTof,300,15010); updateHaptics(15010);
    assert(mockDuty[2]==180 && mockDuty[3]==180); // Real urgency still works.
    Serial.input={'X','M'}; handleCommands();
    frontTof=Range{};
    updateHaptics(16000); updateHaptics(17000);
    assert(mockDuty[2]==180); // Explicit disable/enable rearms the notice.
    pwmFailure=true;
    updateHaptics(17080);
    assert(!motorsReady && !motorsArmed);
    assert(mockDuty[2]==0 && mockDuty[3]==0);
    std::cout << "Alert, freshness, rollover, servo, echo, motor-test and PWM-failure checks passed\n";
}
"""
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)
    (path/"test.cpp").write_text(prelude+body+production+checks)
    subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror",
                    str(path/"test.cpp"),"-o",str(path/"test")],check=True)
    subprocess.run([str(path/"test")],check=True)
