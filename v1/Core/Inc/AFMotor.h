// Adafruit Motor shield library
// copyright Adafruit Industries LLC, 2009
// this code is public domain, enjoy!
// Adapted for STM32F302x8 with HAL

#ifndef _AFMotor_h_
#define _AFMotor_h_

#include <inttypes.h>

#if defined(__AVR__)
    #include <avr/io.h>
    #define MICROSTEPS 16
    #define MOTOR12_64KHZ _BV(CS20)
    #define MOTOR12_8KHZ _BV(CS21)
    #define MOTOR12_2KHZ _BV(CS21) | _BV(CS20)
    #define MOTOR12_1KHZ _BV(CS22)
    #define MOTOR34_64KHZ _BV(CS00)
    #define MOTOR34_8KHZ _BV(CS01)
    #define MOTOR34_1KHZ _BV(CS01) | _BV(CS00)
    #define DC_MOTOR_PWM_RATE   MOTOR34_8KHZ
    #define STEPPER1_PWM_RATE   MOTOR12_64KHZ
    #define STEPPER2_PWM_RATE   MOTOR34_64KHZ

#elif defined(__PIC32MX__)
    #define MICROSTEPS 16
    #define MOTOR12_312KHZ  0
    #define MOTOR12_64KHZ   2
    #define MOTOR12_8KHZ    5
    #define MOTOR12_1KHZ    7
    #define MOTOR34_312KHZ  0
    #define MOTOR34_64KHZ   2
    #define MOTOR34_8KHZ    5
    #define MOTOR34_1KHZ    7
    #define DC_MOTOR_PWM_RATE   MOTOR34_8KHZ
    #define STEPPER1_PWM_RATE   MOTOR12_64KHZ
    #define STEPPER2_PWM_RATE   MOTOR34_64KHZ

#elif defined(STM32F302x8) || defined(USE_HAL_DRIVER)
    // STM32 — PWM керується через HAL, частота задана в CubeMX
    #define MICROSTEPS 16
    #define DC_MOTOR_PWM_RATE   0
    #define STEPPER1_PWM_RATE   0
    #define STEPPER2_PWM_RATE   0

    // Замінники Arduino функцій для STM32
    // _BV(x) — бітовий зсув, аналог AVR макросу
    #ifndef _BV
      #define _BV(x) (1 << (x))
    #endif

    // GPIO стани
    #define HIGH GPIO_PIN_SET
    #define LOW  GPIO_PIN_RESET
    #define OUTPUT 0  // заглушка, GPIO вже налаштований в CubeMX

    // pinMode — нічого не робить, GPIO вже налаштований в CubeMX
    #define pinMode(port, pin, mode)  // no-op on STM32

    // delay — через HAL
    #define delay(ms) HAL_Delay(ms)

    // digitalWrite — через HAL
    #define digitalWrite HAL_GPIO_WritePin

#endif

// Біти в 74HCT595 shift register
#define MOTOR1_A 2
#define MOTOR1_B 3
#define MOTOR2_A 1
#define MOTOR2_B 4
#define MOTOR4_A 5
#define MOTOR4_B 7
#define MOTOR3_A 0
#define MOTOR3_B 6
/*
#define MOTOR4_A 0
#define MOTOR4_B 6
#define MOTOR3_A 5
#define MOTOR3_B 7
*/


// Команди для моторів
#define FORWARD  1
#define BACKWARD 2
#define BRAKE    3
#define RELEASE  4

// Команди для степерів
#define SINGLE     1
#define DOUBLE     2
#define INTERLEAVE 3
#define MICROSTEP  4

// Піни shift register (визначені в main.h через CubeMX)
#define MOTORLATCH  SR_LATCH_GPIO_Port, SR_LATCH_Pin
#define MOTORCLK    SR_CLOCK_GPIO_Port, SR_CLOCK_Pin
#define MOTORENABLE SR_ENABLE_GPIO_Port, SR_ENABLE_Pin
#define MOTORDATA   SR_DATA_GPIO_Port, SR_DATA_Pin

class AFMotorController {
  public:
    AFMotorController(void);
    void enable(void);
    friend class AF_DCMotor;
    void latch_tx(void);
    uint8_t TimerInitalized;
};

class AF_DCMotor {
  public:
    AF_DCMotor(uint8_t motornum, uint8_t freq = DC_MOTOR_PWM_RATE);
    void run(uint8_t);
    void setSpeed(uint8_t);
  private:
    uint8_t motornum, pwmfreq;
};

class AF_Stepper {
  public:
    AF_Stepper(uint16_t, uint8_t);
    void step(uint16_t steps, uint8_t dir, uint8_t style = SINGLE);
    void setSpeed(uint16_t);
    uint8_t onestep(uint8_t dir, uint8_t style);
    void release(void);
    uint16_t revsteps;
    uint8_t steppernum;
    uint32_t usperstep, steppingcounter;
  private:
    uint8_t currentstep;
};

uint8_t getlatchstate(void);

#endif
