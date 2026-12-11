/*
 * ============================================================
 * LINE FOLLOWER ROBOT - FINAL FIRMWARE
 * CPE 3201 (Embedded Systems) & CPE 3202 (Computer Architecture)
 * ============================================================
 * * Group Members:
 * - Jevana Cielo Linga
 * - Ma. Julianna Maravillas
 * - Dinzil Conejos
 * - Roy Lorenz Cardenas
 * * ============================================================
 * CHANGELOG
 * ============================================================
 * v6.7 (Current/Final) - Competition Track Tuning
 * - Finalized PD constants (KP = 45, KD = 0) based on track testing.
 * - Adjusted BASE_SPEED to 90 for optimal cornering without stalling.
 * * v6.5 - Sensor Reliability & Recovery
 * - Implemented a 100us hardware debouncer for PORTD reads to filter noise.
 * - Added panic pivot logic (error 5 / -5) to recover when the line is lost.
 * * v6.0 - Hardware-Aware Motor Bias
 * - Added LEFT_BIAS (30) to mathematically compensate for the physical
 * friction/sluggishness of the left motor gearbox.
 * * v5.1 - PD Controller Integration
 * - Replaced hardcoded if-else state machine with Proportional-Derivative math.
 * - Introduced g_last_error to calculate rate of change (Derivative).
 * * v4.5 - Hardware PWM Initialization
 * - Mapped CCP1 and CCP2 to generate true hardware PWM signals.
 * - Implemented REVERSE_SCALE to limit backward torque during sharp turns.
 * * v3.2 - L298N Motor Driver Logic
 * - Added MotorsDrive() function to abstract L298N pin control (IN1-IN4).
 * - Fixed wiring mismatch (Left motor on OUT3/4, Right motor on OUT1/2).
 * * v2.4 - Initial 5-Sensor Logic Map
 * - Mapped out the 5-bit array from PORTD (RD0-RD4).
 * - Created basic error states from -4 (Far Left) to +4 (Far Right).
 * * v1.0 - Project Skeleton
 * - Set up #pragma configs for XT oscillator (4MHz).
 * - Initialized TRISB (Motors) as output and TRISD (Sensors) as input.
 * ============================================================
 */


#include <xc.h>
#include <stdint.h>


#pragma config FOSC = XT
#pragma config WDTE = OFF
#pragma config PWRTE = ON
#pragma config BOREN = ON
#pragma config LVP = OFF
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF


#define _XTAL_FREQ 4000000UL


// --- TUNING SETTINGS ---
#define BASE_SPEED 90    
#define MAX_SPEED 255
#define REVERSE_SCALE 2    
#define LEFT_BIAS 30        


// --- PID TUNING ---
#define KP 35            
#define KD 5              


int16_t g_last_error = 0;
uint8_t lost_flag = 0;      // Tracks if the robot just lost the line


// Variables to hold the cleaned, debounced sensor data
uint8_t far_left = 0, mid_left = 0, center = 0, mid_right = 0, far_right = 0;


void PWM_Init() {
    TRISCbits.TRISC1 = 0; // CCP2 - Right Motor
    TRISCbits.TRISC2 = 0; // CCP1 - Left Motor
    PR2 = 255;
    T2CON = 0x04;        
    CCP1CON = 0x0C;      
    CCP2CON = 0x0C;
    CCPR1L = 0;
    CCPR2L = 0;
}


void MotorsDrive(int16_t left_speed, int16_t right_speed) {
    // --- SWAPPED: LEFT MOTOR ON OUT3/OUT4 (CCP1, RB0, RB1) ---
    if(left_speed > 0) {
        PORTBbits.RB0 = 1; PORTBbits.RB1 = 0;
        CCPR1L = (left_speed > MAX_SPEED) ? MAX_SPEED : (uint8_t)left_speed;
    } else if(left_speed < 0) {
        PORTBbits.RB0 = 0; PORTBbits.RB1 = 1;
        CCPR1L = ((-left_speed / REVERSE_SCALE) > MAX_SPEED) ? MAX_SPEED : (uint8_t)(-left_speed / REVERSE_SCALE);
    } else {
        PORTBbits.RB0 = 1; PORTBbits.RB1 = 1; // Brake
        CCPR1L = 0;
    }


    // --- SWAPPED: RIGHT MOTOR ON OUT1/OUT2 (CCP2, RB2, RB3) ---
    if(right_speed > 0) {
        PORTBbits.RB2 = 1; PORTBbits.RB3 = 0;
        CCPR2L = (right_speed > MAX_SPEED) ? MAX_SPEED : (uint8_t)right_speed;
    } else if(right_speed < 0) {
        PORTBbits.RB2 = 0; PORTBbits.RB3 = 1;
        CCPR2L = ((-right_speed / REVERSE_SCALE) > MAX_SPEED) ? MAX_SPEED : (uint8_t)(-right_speed / REVERSE_SCALE);
    } else {
        PORTBbits.RB2 = 1; PORTBbits.RB3 = 1; // Brake
        CCPR2L = 0;
    }
}


void main(void) {
    // --- PIN CONFIGURATION ---
    ADCON1 = 0x06;            
    TRISB = 0x00; PORTB = 0x00;
    TRISD = 0xFF;              
   
    PWM_Init();
    __delay_ms(1000);        
   
    while(1) {
        // --- 1. SENSOR DEBOUNCER ---
        uint8_t raw_read_1 = PORTD & 0x1F;
        __delay_us(100); // Micro-delay to let the light stabilize
        uint8_t raw_read_2 = PORTD & 0x1F;
       
        if (raw_read_1 == raw_read_2) {
            far_left  = (raw_read_1 & 0x01) ? 1 : 0; // RD0
            mid_left  = (raw_read_1 & 0x02) ? 1 : 0; // RD1
            center    = (raw_read_1 & 0x04) ? 1 : 0; // RD2
            mid_right = (raw_read_1 & 0x08) ? 1 : 0; // RD3
            far_right = (raw_read_1 & 0x10) ? 1 : 0; // RD4
        }


        int16_t error = 0;
       
        // --- 2. 5-SENSOR ERROR LOGIC MAP ---
        // Left Side
        if      (far_left == 1 && mid_left == 0 && center == 0 && mid_right == 0 && far_right == 0) error = -4;
        else if (far_left == 1 && mid_left == 1 && center == 0 && mid_right == 0 && far_right == 0) error = -3;
        else if (far_left == 0 && mid_left == 1 && center == 0 && mid_right == 0 && far_right == 0) error = -2;
        else if (far_left == 0 && mid_left == 1 && center == 1 && mid_right == 0 && far_right == 0) error = -1;
       
        // Dead Center
        else if (far_left == 0 && mid_left == 0 && center == 1 && mid_right == 0 && far_right == 0) error = 0;  
       
        // Right Side
        else if (far_left == 0 && mid_left == 0 && center == 1 && mid_right == 1 && far_right == 0) error = 1;  
        else if (far_left == 0 && mid_left == 0 && center == 0 && mid_right == 1 && far_right == 0) error = 2;  
        else if (far_left == 0 && mid_left == 0 && center == 0 && mid_right == 1 && far_right == 1) error = 3;  
        else if (far_left == 0 && mid_left == 0 && center == 0 && mid_right == 0 && far_right == 1) error = 4;  
       
        // --- 3. LINE LOST / RECOVERY LOGIC ---
        else if (far_left == 0 && mid_left == 0 && center == 0 && mid_right == 0 && far_right == 0) {
            if (lost_flag == 0) {
                // Instantly brake to kill momentum before pivoting
                MotorsDrive(0, 0);
                __delay_ms(25);
                lost_flag = 1;
            }
            // Assign maximum error in the direction the line was last seen
            error = (g_last_error > 0) ? 5 : -5;
        }
       
        // Catch-all (e.g., T-intersections, 1-1-1-1-1)
        else {
            error = g_last_error;
        }


        // Clear the lost flag the moment ANY sensor finds the line again
        if (error >= -4 && error <= 4) {
            lost_flag = 0;
        }


        // --- 4. PD CALCULATION ---
        int16_t derivative = error - g_last_error;
        int16_t correction = (KP * error) + (KD * derivative);
       
        g_last_error = error;
       
        // --- 5. HARDWARE-AWARE MOTOR DRIVE ---
        // Left motor gets the PID logic PLUS the physical bias correction
        MotorsDrive(BASE_SPEED + correction + LEFT_BIAS, BASE_SPEED - correction);
    }
}
