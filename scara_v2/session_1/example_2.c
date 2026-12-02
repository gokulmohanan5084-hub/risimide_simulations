
#include "halo.h"
#include <math.h>

#define printf sim_printf
extern int sim_printf(const char* fmt, ...);

#define PI 3.141592653589793
#define RAD_TO_DEG(rad) ((rad) * 180.0 / PI)

#define L1 10.0
#define L2 10.0

/* Convert angle to PWM duty cycle */
unsigned int angle_to_duty_us(unsigned int angle)
{
    if (angle > 180) angle = 180;
    return 40000 + (angle * 40000) / 180;
}

/* PWM Initialization */
void initialize_pwm(void)
{
    WRITE_REGISTER(0x40004000, 800000); // PWM1 Period
    WRITE_REGISTER(0x40004040, 800000); // PWM2 Period
    WRITE_REGISTER(0x40004008, 0x01);  // PWM1 Enable
    WRITE_REGISTER(0x40004048, 0x01);  // PWM2 Enable
}

/* Inverse Kinematics */
void inverse_kinematics(float x, float y, float* t1, float* t2)
{
    float d = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2);

    if (d > 1.0) d = 1.0;
    if (d < -1.0) d = -1.0;

    float theta2 = acos(d);
    float theta1 = atan2(y, x) -
                   atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));

    *t1 = RAD_TO_DEG(theta1);
    *t2 = RAD_TO_DEG(theta2);
}

/* Move End-Effector */
void move_to(float x, float y)
{
    float t1, t2;

    inverse_kinematics(x, y, &t1, &t2);

    if (t1 < 0) t1 = 0;
    if (t1 > 180) t1 = 180;

    if (t2 < 0) t2 = 0;
    if (t2 > 180) t2 = 180;

    WRITE_REGISTER(0x40004004,
                   angle_to_duty_us((unsigned int)t1));

    WRITE_REGISTER(0x40004044,
                   angle_to_duty_us((unsigned int)t2));

    delay_us(200);
}

/* Draw Rectangle */
void draw_rectangle(float x1, float y1,
                    float x2, float y2,
                    int points)
{
    float x, y;
    int i;

    /* Side 1: Bottom - Left to Right */
    for (i = 0; i <= points; i++)
    {
        x = x1 + (x2 - x1) * i / points;
        y = y1;
        move_to(x, y);
    }

    /* Side 2: Right - Bottom to Top */
    for (i = 0; i <= points; i++)
    {
        x = x2;
        y = y1 + (y2 - y1) * i / points;
        move_to(x, y);
    }

    /* Side 3: Top - Right to Left */
    for (i = 0; i <= points; i++)
    {
        x = x2 - (x2 - x1) * i / points;
        y = y2;
        move_to(x, y);
    }

    /* Side 4: Left - Top to Bottom */
    for (i = 0; i <= points; i++)
    {
        x = x1;
        y = y2 - (y2 - y1) * i / points;
        move_to(x, y);
    }

    /* Return to Starting Point */
    move_to(x1, y1);
}

void fw_main(void)
{
    initialize_pwm();

    // Stepper Motor Configuration
    // bit0 = ENABLE
    // bit1 = DIR (1 = Forward, 0 = Reverse)
    // bit2 = STEP
    // GPIO_IN bit3 = HOME
    // GPIO_IN bit4 = END

    WRITE_REGISTER(0x40000000, 0x07);

    unsigned int gpio_out = 0x3;
    WRITE_REGISTER(0x40000008, gpio_out);

    unsigned int reg_value = 0;

    for (int i = 0; i < 1000; i++)
    {
        // Generate Step Pulse
        WRITE_REGISTER(0x40000008, gpio_out | 0x4);
        delay_us(20);

        WRITE_REGISTER(0x40000008, gpio_out);
        delay_us(200);

        reg_value = READ_REGISTER(0x40000004);

        printf("register value: 0x%x\n", reg_value);

        if (reg_value & 0x10)
        {
            // END reached: Reverse direction
            gpio_out &= ~0x2;
            WRITE_REGISTER(0x40000008, gpio_out);
        }
        else if (reg_value & 0x08)
        {
            // HOME reached: Forward direction
            gpio_out |= 0x2;
            WRITE_REGISTER(0x40000008, gpio_out);
            break;
        }
    }

    printf("<t:i> <m:fw> Executing SCARA PWM Rectangle Trajectory Test\n");

    while (1)
    {
        /* Draw Rectangle */
        draw_rectangle(-8.0, 10.0,
                       -2.0, 15.0,
                       20);
    }
}
