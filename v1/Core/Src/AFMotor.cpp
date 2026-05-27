// Adafruit Motor shield library
// copyright Adafruit Industries LLC, 2009
// this code is public domain, enjoy!
// Adapted for STM32F302x8 with HAL

#include "main.h"       // HAL + GPIO pins від CubeMX
#include "AFMotor.h"

// htim2 оголошений в main.cpp, тут декларуємо як extern
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim17;

static uint8_t latch_state;

#if (MICROSTEPS == 8)
uint8_t microstepcurve[] = {0, 50, 98, 142, 180, 212, 236, 250, 255};
#elif (MICROSTEPS == 16)
uint8_t microstepcurve[] = {0, 25, 50, 74, 98, 120, 141, 162, 180, 197, 212, 225, 236, 244, 250, 253, 255};
#endif

AFMotorController::AFMotorController(void) {
    TimerInitalized = false;
}

void AFMotorController::enable(void) {
    // GPIO вже налаштований в CubeMX, просто скидаємо стан
    latch_state = 0;
    latch_tx();  // reset shift register
    // Вмикаємо chip (ENABLE = LOW = активний)
    HAL_GPIO_WritePin(SR_ENABLE_GPIO_Port, SR_ENABLE_Pin, GPIO_PIN_RESET);
}

void AFMotorController::latch_tx(void) {
    uint8_t i;

    HAL_GPIO_WritePin(SR_LATCH_GPIO_Port, SR_LATCH_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SR_DATA_GPIO_Port,  SR_DATA_Pin,  GPIO_PIN_RESET);

    for (i = 0; i < 8; i++) {
        HAL_GPIO_WritePin(SR_CLOCK_GPIO_Port, SR_CLOCK_Pin, GPIO_PIN_RESET);

        if (latch_state & _BV(7 - i)) {
            HAL_GPIO_WritePin(SR_DATA_GPIO_Port, SR_DATA_Pin, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(SR_DATA_GPIO_Port, SR_DATA_Pin, GPIO_PIN_RESET);
        }

        HAL_GPIO_WritePin(SR_CLOCK_GPIO_Port, SR_CLOCK_Pin, GPIO_PIN_SET);
    }

    HAL_GPIO_WritePin(SR_LATCH_GPIO_Port, SR_LATCH_Pin, GPIO_PIN_SET);
}

static AFMotorController MC;

/******************************************
               PWM функції для STM32
  Motor1 → TIM17 CH1
  Motor2 → TIM2 CH2
  Motor3 → TIM2 CH3
******************************************/
inline void initPWM1(uint8_t freq) {
    HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1);
}
inline void setPWM1(uint8_t s) {
        __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, s*65535/255);

}

inline void initPWM2(uint8_t freq) {
    //HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}
inline void setPWM2(uint8_t s) {
    //__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, s*65535/255);
}

inline void initPWM3(uint8_t freq) {
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
}
inline void setPWM3(uint8_t s) {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, s*65535/255);
}

inline void initPWM4(uint8_t freq) {
    // Motor3 не має PWM на цьому борді — заглушка
}
inline void setPWM4(uint8_t s) {
    // Motor3 без PWM
}

/******************************************
               DC MOTORS
******************************************/
AF_DCMotor::AF_DCMotor(uint8_t num, uint8_t freq) {
    motornum = num;
    pwmfreq  = freq;

    switch (num) {
    case 1:
        latch_state &= ~_BV(MOTOR1_A) & ~_BV(MOTOR1_B);
        MC.latch_tx();
        initPWM1(freq);
        break;
    case 2:
        latch_state &= ~_BV(MOTOR2_A) & ~_BV(MOTOR2_B);
        MC.latch_tx();
        //initPWM2(freq);
        break;
    case 3:
        latch_state &= ~_BV(MOTOR3_A) & ~_BV(MOTOR3_B);
        MC.latch_tx();
        initPWM3(freq);
        break;
    case 4:
        latch_state &= ~_BV(MOTOR4_A) & ~_BV(MOTOR4_B);
        MC.latch_tx();
        initPWM4(freq);
        break;
    }
}

void AF_DCMotor::run(uint8_t cmd) {
    uint8_t a, b;
    switch (motornum) {
    case 1: a = MOTOR1_A; b = MOTOR1_B; break;
    case 2: a = MOTOR2_A; b = MOTOR2_B; break;
    case 3: a = MOTOR3_A; b = MOTOR3_B; break;
    case 4: a = MOTOR4_A; b = MOTOR4_B; break;
    default: return;
    }

    switch (cmd) {
    case FORWARD:
        latch_state |=  _BV(a);
        latch_state &= ~_BV(b);
        MC.latch_tx();
        break;
    case BACKWARD:
        latch_state &= ~_BV(a);
        latch_state |=  _BV(b);
        MC.latch_tx();
        break;
    case RELEASE:
        latch_state &= ~_BV(a);
        latch_state &= ~_BV(b);
        MC.latch_tx();
        break;
    }
}

void AF_DCMotor::setSpeed(uint8_t speed) {
    switch (motornum) {
    case 1: setPWM1(speed); break;
    case 2: setPWM2(speed); break;
    case 3: setPWM3(speed); break;
    case 4: setPWM4(speed); break;
    }
}

/******************************************
               STEPPERS
******************************************/
AF_Stepper::AF_Stepper(uint16_t steps, uint8_t num) {
    revsteps    = steps;
    steppernum  = num;
    currentstep = 0;

    if (steppernum == 1) {
        latch_state &= ~_BV(MOTOR1_A) & ~_BV(MOTOR1_B) &
                       ~_BV(MOTOR2_A) & ~_BV(MOTOR2_B);
        MC.latch_tx();
        initPWM1(STEPPER1_PWM_RATE);
        initPWM2(STEPPER1_PWM_RATE);
        setPWM1(255);
        setPWM2(255);
    } else if (steppernum == 2) {
        latch_state &= ~_BV(MOTOR3_A) & ~_BV(MOTOR3_B) &
                       ~_BV(MOTOR4_A) & ~_BV(MOTOR4_B);
        MC.latch_tx();
        initPWM3(STEPPER2_PWM_RATE);
        initPWM4(STEPPER2_PWM_RATE);
        setPWM3(255);
        setPWM4(255);
    }
}

void AF_Stepper::setSpeed(uint16_t rpm) {
    usperstep = 60000000 / ((uint32_t)revsteps * (uint32_t)rpm);
    steppingcounter = 0;
}

void AF_Stepper::release(void) {
    if (steppernum == 1) {
        latch_state &= ~_BV(MOTOR1_A) & ~_BV(MOTOR1_B) &
                       ~_BV(MOTOR2_A) & ~_BV(MOTOR2_B);
        MC.latch_tx();
    } else if (steppernum == 2) {
        latch_state &= ~_BV(MOTOR3_A) & ~_BV(MOTOR3_B) &
                       ~_BV(MOTOR4_A) & ~_BV(MOTOR4_B);
        MC.latch_tx();
    }
}

void AF_Stepper::step(uint16_t steps, uint8_t dir, uint8_t style) {
    uint32_t uspers = usperstep;
    uint8_t ret = 0;

    if (style == INTERLEAVE) {
        uspers /= 2;
    } else if (style == MICROSTEP) {
        uspers /= MICROSTEPS;
        steps  *= MICROSTEPS;
    }

    while (steps--) {
        ret = onestep(dir, style);
        HAL_Delay(uspers / 1000);
        steppingcounter += (uspers % 1000);
        if (steppingcounter >= 1000) {
            HAL_Delay(1);
            steppingcounter -= 1000;
        }
    }

    if (style == MICROSTEP) {
        while ((ret != 0) && (ret != MICROSTEPS)) {
            ret = onestep(dir, style);
            HAL_Delay(uspers / 1000);
            steppingcounter += (uspers % 1000);
            if (steppingcounter >= 1000) {
                HAL_Delay(1);
                steppingcounter -= 1000;
            }
        }
    }
}

uint8_t AF_Stepper::onestep(uint8_t dir, uint8_t style) {
    uint8_t a, b, c, d;
    uint8_t ocrb, ocra;

    ocra = ocrb = 255;

    if (steppernum == 1) {
        a = _BV(MOTOR1_A);
        b = _BV(MOTOR2_A);
        c = _BV(MOTOR1_B);
        d = _BV(MOTOR2_B);
    } else if (steppernum == 2) {
        a = _BV(MOTOR3_A);
        b = _BV(MOTOR4_A);
        c = _BV(MOTOR3_B);
        d = _BV(MOTOR4_B);
    } else {
        return 0;
    }

    if (style == SINGLE) {
        if ((currentstep / (MICROSTEPS / 2)) % 2) {
            if (dir == FORWARD) currentstep += MICROSTEPS / 2;
            else                currentstep -= MICROSTEPS / 2;
        } else {
            if (dir == FORWARD) currentstep += MICROSTEPS;
            else                currentstep -= MICROSTEPS;
        }
    } else if (style == DOUBLE) {
        if (!(currentstep / (MICROSTEPS / 2) % 2)) {
            if (dir == FORWARD) currentstep += MICROSTEPS / 2;
            else                currentstep -= MICROSTEPS / 2;
        } else {
            if (dir == FORWARD) currentstep += MICROSTEPS;
            else                currentstep -= MICROSTEPS;
        }
    } else if (style == INTERLEAVE) {
        if (dir == FORWARD) currentstep += MICROSTEPS / 2;
        else                currentstep -= MICROSTEPS / 2;
    }

    if (style == MICROSTEP) {
        if (dir == FORWARD) currentstep++;
        else                currentstep--;

        currentstep += MICROSTEPS * 4;
        currentstep %= MICROSTEPS * 4;

        ocra = ocrb = 0;
        if (currentstep < MICROSTEPS) {
            ocra = microstepcurve[MICROSTEPS - currentstep];
            ocrb = microstepcurve[currentstep];
        } else if (currentstep < MICROSTEPS * 2) {
            ocra = microstepcurve[currentstep - MICROSTEPS];
            ocrb = microstepcurve[MICROSTEPS * 2 - currentstep];
        } else if (currentstep < MICROSTEPS * 3) {
            ocra = microstepcurve[MICROSTEPS * 3 - currentstep];
            ocrb = microstepcurve[currentstep - MICROSTEPS * 2];
        } else if (currentstep < MICROSTEPS * 4) {
            ocra = microstepcurve[currentstep - MICROSTEPS * 3];
            ocrb = microstepcurve[MICROSTEPS * 4 - currentstep];
        }
    }

    currentstep += MICROSTEPS * 4;
    currentstep %= MICROSTEPS * 4;

    if (steppernum == 1) {
        setPWM1(ocra);
        setPWM2(ocrb);
    } else if (steppernum == 2) {
        setPWM3(ocra);
        setPWM4(ocrb);
    }

    latch_state &= ~a & ~b & ~c & ~d;

    if (style == MICROSTEP) {
        if (currentstep < MICROSTEPS)              latch_state |= a | b;
        if (currentstep < MICROSTEPS * 2)          latch_state |= b | c;
        if (currentstep < MICROSTEPS * 3)          latch_state |= c | d;
        if (currentstep < MICROSTEPS * 4)          latch_state |= d | a;
    } else {
        switch (currentstep / (MICROSTEPS / 2)) {
        case 0: latch_state |= a;      break;
        case 1: latch_state |= a | b;  break;
        case 2: latch_state |= b;      break;
        case 3: latch_state |= b | c;  break;
        case 4: latch_state |= c;      break;
        case 5: latch_state |= c | d;  break;
        case 6: latch_state |= d;      break;
        case 7: latch_state |= d | a;  break;
        }
    }

    MC.latch_tx();
    return currentstep;
}
