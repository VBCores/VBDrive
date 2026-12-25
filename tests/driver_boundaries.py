#!/usr/bin/env python3
"""Exercise the production drivers with GPIO, timer and delay doubles, with and without DEBUG."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
lib = root / 'Drivers/libvoltbro'
hal = r'''
#pragma once
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>

#define HAL_ADC_MODULE_ENABLED
#define HAL_TIM_MODULE_ENABLED
#define assert_param(expr) assert(expr)
#define ADC_SINGLE_ENDED 0
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define TIM_CHANNEL_3 2
#define TIM_CHANNEL_ALL 7
#define TIM_CR1_CMS 0x60U
#define TIM_CR1_DITHEN 0x1000U

struct GPIO_TypeDef { unsigned bits = 0; };
enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef* p, uint16_t x) {
    return p->bits & x ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef* p, uint16_t x, GPIO_PinState v) {
    if (v) p->bits |= x; else p->bits &= ~x;
}
void HAL_GPIO_TogglePin(GPIO_TypeDef* p, uint16_t x) { p->bits ^= x; }

struct TIM_TypeDef {
    uint32_t CCR1=0, CCR2=0, CCR3=0, ARR=1999, CNT=0, PSC=159, CR1=0;
    bool down=false, wide=false;
};
struct TIM_HandleTypeDef { TIM_TypeDef* Instance; };
struct ADC_HandleTypeDef {};
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
#define IS_TIM_PERIOD(t,v) ((v)>0 && ((t)->Instance->wide || (v)<=UINT16_MAX))
#define __HAL_TIM_SET_AUTORELOAD(t,v) ((t)->Instance->ARR=(v))
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->Instance->CCR1=(v))
#define __HAL_TIM_GET_COMPARE(t,c) ((t)->Instance->CCR1)
#define __HAL_TIM_GetCounter(t) ((t)->Instance->CNT)
#define __HAL_TIM_IS_TIM_COUNTING_DOWN(t) ((t)->Instance->down)
auto HAL_TIM_PWM_Start(TIM_HandleTypeDef*,uint32_t) { return HAL_OK; }
auto HAL_TIM_Encoder_Start(TIM_HandleTypeDef*,uint32_t) { return HAL_OK; }
void HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*,int) {}
void HAL_ADC_Start_DMA(ADC_HandleTypeDef*,uint32_t*,int) {}
unsigned delay_ms = 0;
void HAL_Delay(unsigned ms) { delay_ms += ms; }
uint32_t __get_PRIMASK() { return 0; }
void __set_PRIMASK(uint32_t) {}
void __disable_irq() {}
void arm_abs_f32(float* a,float* b,int) { *b = std::fabs(*a); }
'''

program = r'''
#include "voltbro/encoders/dc_incremental/dc_incremental.hpp"
#include "voltbro/devices/blheli_s.hpp"
#include "voltbro/devices/impeller.hpp"
#include "voltbro/motors/stepper/stepper.hpp"
#include "voltbro/motors/bldc/bldc.cpp"
#include "voltbro/encoders/hall_sensor/hall_sensor.cpp"
#include "voltbro/motors/bldc/six_step/six_step_controller.cpp"

struct Bridge : BaseInverter {
    void start() override {}
    void update() override {}
    void supply(float v) { busV = v; }
};

int main() {
    TIM_TypeDef tim;
    TIM_HandleTypeDef handle{&tim};
    GPIO_TypeDef pins, hall;
    // Cross both timer boundaries repeatedly, including the 535 -> 999 reverse-wrap case.
    for (int cpr : {1000, 1024, 16383, 65535}) {
        DCIncrementalEncoder encoder(&handle,cpr);
        assert(encoder.init()==HAL_OK);
        int position=0;
        for (int direction : {-1,1,1,-1}) {
            tim.down = direction<0;
            for (int i=0; i<131080; ++i) {
                position += direction;
                tim.CNT = static_cast<uint16_t>(position);
                encoder.update_value();
                const int phase = (position % cpr + cpr) % cpr;
                assert(encoder.get_value()==phase);
                assert(encoder.get_revolutions()==(position-phase)/cpr);
            }
        }
    }
    DCIncrementalEncoder invalid(&handle,0);
    assert(invalid.init()==HAL_ERROR);
    invalid.update_value();

    hall.bits=1;
    HallSensor sensor(6,false,&hall,1,&hall,2,&hall,4,
                      {HallPhase::PHASE_A,HallPhase::PHASE_B,HallPhase::PHASE_C});
    assert(!sensor.handle_hall_channel());
    HallSensor trusted(6,false,&hall,1,&hall,2,&hall,4,
                       {HallPhase::PHASE_A,HallPhase::PHASE_B,HallPhase::PHASE_C},true);
    assert(!trusted.handle_hall_channel(8) && trusted.get_step()==EncoderStep::AB);
    assert(trusted.handle_hall_channel(2) && trusted.get_step()==EncoderStep::AC);
    hall.bits=3;
    assert(sensor.handle_hall_channel());
    assert(!sensor.handle_hall_channel() && sensor.get_value()==0);

    // One high and one low interval must fit, including at the limits of a 16-bit ARR.
    GpioPin pin(&pins,1);
    StepperMotorSimple step({pin,pin,pin,pin,pin,pin,pin,pin,pin,pin,0,&handle},GpioPin(&pins,2));
    step.set_pulse_freq(1000,true);
    assert(tim.ARR==999 && tim.CCR1==10 && pin.isSet());
    step.set_pulse_freq(16,false);
    assert(tim.ARR==62499 && tim.CCR1==10 && pin.isReset());
    for (unsigned freq : {0U,15U,100000U,1000001U}) {
        step.set_pulse_freq(freq,true);
        assert(tim.CCR1==0 && pin.isReset());
    }
    step.set_pulse_freq(90909,true);
    assert(tim.ARR==10 && tim.CCR1==10);
    tim.CR1=TIM_CR1_DITHEN;
    step.set_pulse_freq(1000,false);
    assert(tim.CCR1==0 && pin.isSet());
    tim.CR1=0;
    tim.wide=true;
    step.set_pulse_freq(1,true);
    assert(tim.ARR==999999 && tim.CCR1==10);
    tim.CR1=TIM_CR1_CMS;
    step.set_pulse_freq(1000,true);
    assert(tim.ARR==500 && tim.CCR1==10);
    step.set_pulse_freq(50000,true);
    assert(tim.CCR1==0);
    tim.CR1=0;

    // A wide period must allow a full signed command without int16_t sign reversal.
    tim.ARR=65535;
    hall.bits=1;
    assert(sensor.handle_hall_channel() && sensor.get_step()==EncoderStep::AB);
    Bridge bridge;
    bridge.supply(24);
    DriveRuntimeConfig runtime{};
    DriveInfo info{1,2,2,1,1,1,1,std::array{GpioPin(&pins,1),GpioPin(&pins,2),GpioPin(&pins,4)},
                   GpioPin(&pins,8),{14,1}};
    SixStepController motor(runtime,info,&handle,bridge,sensor);
    assert(motor.start()==HAL_OK);
    for (bool invert : {false,true}) {
        sensor.is_inverted=invert;
        for (int sign : {-1,1}) {
            assert(motor.set_voltage_point(sign*24.0f));
            motor.update();
            assert(motor.is_on());
            const bool reverse=(sign<0)!=invert;
            assert(tim.CCR1==(reverse ? 0U : 62258U));
            assert(tim.CCR2==(reverse ? 62258U : 0U));
            assert(tim.CCR3==0);
        }
    }
    motor.flow_direction(DrivePhase::PHASE_A,DrivePhase::PHASE_B,INT16_MIN);
    motor.set_pwm();
    assert(tim.CCR2==32768);
    for (float voltage : {0.0f,-1.0f,0.001f,INFINITY,NAN}) {
        bridge.supply(voltage);
        assert(motor.start()==HAL_OK && motor.set_voltage_point(24.0f));
        motor.update();
        assert(!motor.is_on() && !(pins.bits & 8));
    }
    bridge.supply(24);
    for (uint32_t period : {0U,65536U,UINT32_MAX}) {
        tim.ARR=period;
        SixStepController invalid_period(runtime,info,&handle,bridge,sensor);
        assert(invalid_period.start()==HAL_OK && invalid_period.set_voltage_point(1.0f));
        invalid_period.update();
        assert(!invalid_period.is_on() && !(pins.bits & 8));
    }

    tim.ARR=1999;
    Impeller fan(&handle,0);
    BasicServo servo(&handle,0);
    fan.start(); servo.start();
    for (float v : {-1.0f,1.1f,NAN,INFINITY}) {
        fan.set_power(v); assert(tim.CCR1==0);
        servo.set_pulse(v); assert(tim.CCR1==1000);
    }
    fan.set_power(1); assert(tim.CCR1==1999);
    servo.set_pulse(.5f); assert(tim.CCR1==1500);
    tim.ARR=UINT32_MAX;
    fan.set_power(1); assert(tim.CCR1==UINT32_MAX);
    fan.stop(); fan.set_power(.5f); assert(tim.CCR1==0);
    servo.stop(); servo.set_pulse(.5f); assert(tim.CCR1==1000);
    tim.ARR=1999;

    auto esc=std::make_shared<BLHeli_SController>(&handle,0);
    esc->start();
    delay_ms=0;
    rising_arm(esc); assert(delay_ms==1000 && tim.CCR1>1000);
    falling_arm(esc); assert(delay_ms==2000 && tim.CCR1==1007);
    std::array pair{esc,esc};
    rising_arm(pair); falling_arm(pair);
    assert(delay_ms==6000 && tim.CCR1==1007);
}
'''

with tempfile.TemporaryDirectory(prefix='vbdrive-drivers-') as directory:
    tmp = Path(directory)
    (tmp / 'stm32g4xx_hal.h').write_text(hal)
    for name in ('stm32g4xx_hal_conf.h', 'stm32g4xx.h', 'arm_math.h'):
        (tmp / name).touch()
    (tmp / 'check.cpp').write_text(program)
    for flags in ([], ['-DDEBUG']):
        subprocess.run(['c++', '-std=c++20', '-O2', '-DSTM32G', '-DSTM32G4', *flags,
                        '-I'+str(tmp), '-I'+str(lib), str(tmp/'check.cpp'), '-o', str(tmp/'check')], check=True)
        subprocess.run([tmp/'check'], check=True)
print('PASS: encoder wrap, Hall, step timer, six-step PWM, servo, impeller and BLHeli in normal and DEBUG builds')
