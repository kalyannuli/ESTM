/*
 * main.c  —  Raspberry Pi target process
 * ========================================
 * This is your embedded / target application.
 * It calls tm_responder_start() once, then runs its normal loop.
 * The responder thread runs in the background and answers READ/WRITE
 * commands from the PC ESTM GUI.
 *
 * 100+ global variables are declared here so you can test mass
 * monitoring from the PC tool.  In a real project these would be your
 * actual system variables (motor speed, sensor data, flags, etc.).
 *
 * Build:
 *   make              (cross-compile for RPi4)
 *   make native       (build with native gcc for local testing)
 */

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>
#include <time.h>
#include "tm_responder.h"

/* ═══════════════════════════════════════════════════════════════════
   GLOBAL VARIABLES  —  monitored by the PC ESTM tool
   (all declared at file scope so they are in the .bss / .data section
   and appear with fixed addresses in the ELF symbol table)
   ═══════════════════════════════════════════════════════════════════ */

/* ── Motor / Drive variables ────────────────────────────────────── */
int   Mtr_Speed         = 0;     /* rpm                      */
int   Mtr_Cmd           = 0;     /* commanded speed          */
int   Mtr_Current       = 0;     /* mA                       */
int   Mtr_Torque        = 0;     /* Nm * 100                 */
int   Mtr_Temp          = 0;     /* °C                       */
int   Mtr_Fault_Code    = 0;
char  Mtr_Enable        = 0;     /* bool flag                */
char  Mtr_Direction     = 0;     /* 0=fwd 1=rev              */
float Mtr_Speed_Flt     = 0.0f;
float Mtr_Eff           = 0.0f;  /* efficiency 0–1           */

/* ── Sensor / Input variables ───────────────────────────────────── */
int   Input_Volt        = 0;     /* mV                       */
int   Input_Curr        = 0;     /* mA                       */
float Batt_SoC          = 0.0f;  /* state-of-charge 0–100 %  */
float Batt_Temp         = 0.0f;  /* °C                       */
int   Batt_Volt         = 0;     /* mV                       */
int   Batt_Curr         = 0;     /* mA                       */
float Temp_Ambient      = 0.0f;
float Temp_Heatsink     = 0.0f;
float Temp_PCB          = 0.0f;
int   Pressure_Pa       = 0;
int   Humidity_Pct      = 0;

/* ── Status / Flag variables ────────────────────────────────────── */
char  Air_In_Flg        = 0;
char  Door_Open_Flg     = 0;
char  Fault_Flg         = 0;
char  Warning_Flg       = 0;
char  Ready_Flg         = 0;
char  Run_Flg           = 0;
char  Safety_Ok         = 0;
char  Comm_Ok           = 0;
char  Calibrated_Flg    = 0;
char  Overheat_Flg      = 0;
int   Fault_Register    = 0;
int   Warning_Register  = 0;
int   Status_Word       = 0;

/* ── Control variables ──────────────────────────────────────────── */
float Kp                = 0.5f;
float Ki                = 0.1f;
float Kd                = 0.05f;
float Setpoint          = 0.0f;
float Error             = 0.0f;
float Integral          = 0.0f;
float Derivative        = 0.0f;
float PID_Output        = 0.0f;
float Feedforward       = 0.0f;
int   Ctrl_Mode         = 0;     /* 0=off 1=speed 2=torque   */
int   Ctrl_Loop_Hz      = 1000;

/* ── Communication counters ─────────────────────────────────────── */
int   Can_Tx_Count      = 0;
int   Can_Rx_Count      = 0;
int   Can_Err_Count     = 0;
int   Uart_Tx_Count     = 0;
int   Uart_Rx_Count     = 0;
int   Eth_Tx_Bytes      = 0;
int   Eth_Rx_Bytes      = 0;
int   Eth_Err_Count     = 0;

/* ── Timing / performance ───────────────────────────────────────── */
int   Loop_Time_Us      = 0;    /* main loop execution time  */
int   Loop_Max_Us       = 0;    /* worst-case loop time      */
int   Sys_Tick_Ms       = 0;    /* millisecond tick counter  */
int   Uptime_Sec        = 0;    /* seconds since boot        */
int   CPU_Load_Pct      = 0;    /* 0–100                     */
int   Free_Heap         = 0;    /* bytes                     */

/* ── Analog / ADC channels ──────────────────────────────────────── */
int   ADC_Ch0           = 0;
int   ADC_Ch1           = 0;
int   ADC_Ch2           = 0;
int   ADC_Ch3           = 0;
int   ADC_Ch4           = 0;
int   ADC_Ch5           = 0;
int   ADC_Ch6           = 0;
int   ADC_Ch7           = 0;
float ADC_Ch0_V         = 0.0f;
float ADC_Ch1_V         = 0.0f;
float ADC_Ch2_V         = 0.0f;
float ADC_Ch3_V         = 0.0f;

/* ── PWM / Output channels ──────────────────────────────────────── */
int   PWM_Ch0_Duty      = 0;   /* 0–10000 (0.00–100.00 %)   */
int   PWM_Ch1_Duty      = 0;
int   PWM_Ch2_Duty      = 0;
int   PWM_Ch3_Duty      = 0;
int   PWM_Freq_Hz       = 20000;

/* ── Position / Encoder ─────────────────────────────────────────── */
int   Enc_Count         = 0;
int   Enc_Speed         = 0;   /* counts/s                  */
float Pos_Deg           = 0.0f;
float Pos_Rad           = 0.0f;
float Vel_Rpm           = 0.0f;
float Vel_RadS          = 0.0f;
float Accel_RadS2       = 0.0f;

/* ── Inverter / Power stage ─────────────────────────────────────── */
float Vdc_Bus           = 0.0f;
float Ia                = 0.0f;
float Ib                = 0.0f;
float Ic                = 0.0f;
float Id                = 0.0f;  /* d-axis current (FOC)      */
float Iq                = 0.0f;  /* q-axis current (FOC)      */
float Vd                = 0.0f;
float Vq                = 0.0f;
float Flux_Est          = 0.0f;
int   Modulation_Idx    = 0;   /* 0–10000                   */

/* ── Thermal management ─────────────────────────────────────────── */
float IGBT_Temp_U       = 0.0f;
float IGBT_Temp_V       = 0.0f;
float IGBT_Temp_W       = 0.0f;
int   Fan_Speed_RPM     = 0;
char  Fan_Enable        = 0;
int   Thermal_Derating  = 0;   /* 0–100 % power reduction   */

/* ── State machine ──────────────────────────────────────────────── */
int   State_Current     = 0;
int   State_Previous    = 0;
int   State_Next        = 0;
int   Event_Register    = 0;
int   Transition_Count  = 0;

/* ═══════════════════════════════════════════════════════════════════ */

/* Simple sine-based simulation tick — updates all variables        */
static void simulation_tick(int tick)
{
    double t  = tick * 0.1;
    double s  = sin(t);
    double c  = cos(t);
    double t2 = tick * 0.05;

    /* Motor */
    Mtr_Speed      = (int)(1500.0 + 500.0 * s);
    Mtr_Cmd        = 1500;
    Mtr_Current    = (int)(8000.0 + 2000.0 * s);
    Mtr_Torque     = (int)(1200.0 + 400.0  * c);
    Mtr_Temp       = 45 + (int)(10.0 * fabs(s));
    Mtr_Enable     = 1;
    Mtr_Direction  = (Mtr_Speed >= 0) ? 0 : 1;
    Mtr_Speed_Flt  = (float)Mtr_Speed;
    Mtr_Eff        = (float)(0.90 + 0.05 * c);
    Mtr_Fault_Code = 0;

    /* Battery / inputs */
    Input_Volt     = (int)(48000.0 + 500.0 * c);
    Input_Curr     = Mtr_Current;
    Batt_Volt      = Input_Volt;
    Batt_Curr      = Input_Curr;
    Batt_SoC       = (float)(75.0 + 5.0 * sin(t * 0.01));
    Batt_Temp      = (float)(28.0 + 3.0 * s);
    Temp_Ambient   = 25.0f;
    Temp_Heatsink  = (float)(55.0 + 10.0 * fabs(s));
    Temp_PCB       = (float)(40.0 + 5.0  * fabs(c));
    Pressure_Pa    = 101325;
    Humidity_Pct   = 60;

    /* Flags */
    Ready_Flg      = 1;
    Run_Flg        = 1;
    Safety_Ok      = 1;
    Comm_Ok        = 1;
    Air_In_Flg     = (char)(tick % 20 == 0 ? 1 : 0);
    Overheat_Flg   = (Temp_Heatsink > 70.0f) ? 1 : 0;
    Fault_Flg      = Overheat_Flg;
    Warning_Flg    = (Temp_Heatsink > 60.0f) ? 1 : 0;
    Status_Word    = (Ready_Flg) | (Run_Flg << 1) |
                     (Safety_Ok << 2) | (Fault_Flg << 3);

    /* PID */
    Setpoint       = 1500.0f;
    Error          = Setpoint - (float)Mtr_Speed;
    Integral       += Error * 0.001f;
    Derivative     = -(float)(500.0 * c);
    PID_Output     = Kp * Error + Ki * Integral + Kd * Derivative;

    /* Comms counters */
    Can_Tx_Count   += 10;
    Can_Rx_Count   += 9;
    Uart_Tx_Count  += 5;
    Eth_Tx_Bytes   += 1500;
    Eth_Rx_Bytes   += 300;

    /* Timing */
    Sys_Tick_Ms    = tick * 100;
    Uptime_Sec     = tick / 10;
    Loop_Time_Us   = 80 + (int)(20.0 * fabs(s));
    Loop_Max_Us    = (Loop_Time_Us > Loop_Max_Us)
                     ? Loop_Time_Us : Loop_Max_Us;
    CPU_Load_Pct   = 15 + (int)(10.0 * fabs(s));
    Free_Heap      = 524288 - (tick * 4) % 8192;

    /* ADC (simulate 12-bit values) */
    ADC_Ch0 = 2048 + (int)(800.0 * s);
    ADC_Ch1 = 1024 + (int)(400.0 * c);
    ADC_Ch2 = 3000 + (int)(200.0 * sin(t2));
    ADC_Ch3 = 512  + (int)(100.0 * cos(t2));
    ADC_Ch4 = 2048;
    ADC_Ch5 = 1500;
    ADC_Ch6 = 800  + (int)(200.0 * s);
    ADC_Ch7 = 300;
    ADC_Ch0_V = ADC_Ch0 * 3.3f / 4095.0f;
    ADC_Ch1_V = ADC_Ch1 * 3.3f / 4095.0f;
    ADC_Ch2_V = ADC_Ch2 * 3.3f / 4095.0f;
    ADC_Ch3_V = ADC_Ch3 * 3.3f / 4095.0f;

    /* PWM */
    PWM_Ch0_Duty   = 5000 + (int)(4000.0 * s);
    PWM_Ch1_Duty   = 3000 + (int)(2000.0 * c);
    PWM_Ch2_Duty   = 7500;
    PWM_Ch3_Duty   = 2500;

    /* Encoder / position */
    Enc_Count      += (int)(Mtr_Speed / 600);  /* ticks per 100ms */
    Enc_Speed       = (int)(Mtr_Speed * 100 / 60);
    Pos_Deg         = (float)fmod(t * 57.2958, 360.0);
    Pos_Rad         = (float)fmod(t, 6.2832);
    Vel_Rpm         = (float)Mtr_Speed;
    Vel_RadS        = Vel_Rpm * 0.10472f;
    Accel_RadS2     = (float)(50.0 * c);

    /* Inverter */
    Vdc_Bus         = (float)(Input_Volt / 1000.0);
    Ia              = (float)(Mtr_Current / 1000.0 * (0.9 + 0.1*s));
    Ib              = (float)(Mtr_Current / 1000.0 * (0.9 + 0.1*c));
    Ic              = -(Ia + Ib);
    Id              = 0.5f;
    Iq              = (float)(Mtr_Current / 1000.0);
    Vd              = 2.0f;
    Vq              = (float)(Vdc_Bus * 0.65 * s);
    Flux_Est        = (float)(0.15 + 0.01 * fabs(s));
    Modulation_Idx  = (int)(8000.0 + 1500.0 * fabs(s));

    /* Thermal */
    IGBT_Temp_U     = Temp_Heatsink + (float)(2.0 * s);
    IGBT_Temp_V     = Temp_Heatsink + (float)(1.5 * c);
    IGBT_Temp_W     = Temp_Heatsink - (float)(1.0 * s);
    Fan_Speed_RPM   = (Overheat_Flg) ? 4000 : 2000;
    Fan_Enable      = 1;
    Thermal_Derating = (int)(fmax(0, (Temp_Heatsink - 60.0) * 5.0));

    /* State machine */
    State_Previous  = State_Current;
    State_Current   = 2;   /* RUNNING */
    State_Next      = 2;
    Transition_Count += (State_Current != State_Previous) ? 1 : 0;
}

/* ─────────────────────────────────────────────────────────────────── */
int main(void)
{
    printf("==============================================\n");
    printf(" ESTM Target Process — Raspberry Pi 4\n");
    printf("==============================================\n");

    /* Start the TM responder BEFORE the main loop */
    if (tm_responder_start() != 0) {
        fprintf(stderr, "[ERROR] Failed to start TM responder — "
                        "check port %d is free\n", TM_RESPONDER_PORT);
        /* Not fatal — continue without monitoring */
    }

    printf("[INFO] TM Responder listening on port %d\n", TM_RESPONDER_PORT);
    printf("[INFO] Connect with ESTM GUI on the PC.\n");
    printf("[INFO] Running simulation loop (Ctrl+C to stop).\n\n");

    int tick = 0;
    while (1) {
        simulation_tick(tick++);

        /* 100 ms loop */
        struct timespec ts = {0, 100000000L};
        nanosleep(&ts, NULL);
    }

    tm_responder_stop();
    return 0;
}
