#include <Stdlib.h>
#include <String.h>
#include <math.h>
#include <Psim.h>

//======================================================================
// psim_pwm_alignment.c
//
// Same controller as psim_current_pi.c. Only the PWM generation differs, so
// that PSIM reproduces the positive/negative half-cycle Vbus ripple asymmetry
// seen on the bench (18 V vs 27 V p-p at 700 W, line peak, 2026-11-13).
//
// Why psim_current_pi.c cannot show it:
//   1. Its carrier is a sawtooth. The DSP uses an up-down (triangle) counter,
//      and the effect is about which SIDE of the triangle a pulse sits on.
//   2. Its carrier runs at 85 kHz. The DSP switches at 20 kHz, in step with
//      the 20 kHz sampling.
//   3. It assigns Q / 1-Q to the pins by the sign of Vac, so the boost arm and
//      the discharge arm keep the same timing in both half cycles. The DSP
//      (before the fix) kept the same PIN timing instead, so the two arms
//      traded places on the carrier at every zero crossing.
//
// What this file does instead:
//   - one 20 kHz triangle carrier "tri" (0 at CTR=0, 1 at CTR=PRD), built
//     from the same step counter that triggers the control code, so the
//     sample instant is exactly CTR=0, as on the DSP
//   - Buck high side on while tri < D            (centred on CTR=0, = EPWM3A)
//   - PFC arms placed on the carrier according to PWM_MODE (below)
//   - optional one-cycle delay between computing a duty and using it, which
//     is what the DSP's shadow registers do
//
// Use a fixed time step that divides 50 us into an EVEN number of steps.
// 0.5 us (100 steps) is the minimum; 0.1 us (500 steps) gives 0.4 % duty
// resolution and a cleaner current.
//======================================================================

//----- which PWM placement to simulate --------------------------------
//   0 : ORIGINAL DSP behaviour. EPWM1A is always centred on CTR=0.
//         Vac > 0 : EPWM1A = discharge arm (1-d)  -> discharge about CTR=0
//         Vac < 0 : EPWM1A = boost arm (d)        -> discharge about CTR=PRD
//       Expect a larger 20 kHz Vbus ripple in the negative half cycle.
//   1 : ALIGNED (current main.c). The discharge arm is centred on CTR=0 in
//       both half cycles. Expect the two half cycles to look the same.
//   2 : ORIGINAL until T_SWITCH seconds, ALIGNED afterwards - one run shows
//       the asymmetry and then shows it disappear.
#define PWM_MODE        2
#define T_SWITCH        0.60

// 1 = a duty computed at one CTR=0 takes effect at the next CTR=0 (DSP shadow load)
// 0 = takes effect immediately (what psim_current_pi.c does)
#define ONE_CYCLE_DELAY 1

//     Kp + Ki/s = Ki*(s/wz + 1)/s ,  wz = Ki/Kp
//     s -> (z-1)/Ts
//     C(z) = [Kp(z-1) + Ki*Ts]/(z-1)
//     u[n] = u[n-1] + Kp*(e[n]-e[n-1]) + Ki*Ts*e[n]
#define PI_CONST    3.14159265358979
#define TWO_PI      (2.0 * PI_CONST)

#define I_LOOP_K    7.0      // Kp = I_LOOP_K / Vbus
#define I_LOOP_FZ   360.0    // PI zero
#define I_SUM_LIM   1.0      // I limit

float Vac = 0, Vbus = 0, Vo = 0, Iac = 0;
float theta = 0;

float duty = 0, duty_buck = 0;           // computed this control cycle
float duty_act = 0, duty_buck_act = 0;   // what the PWM is actually using
float duty_raw = 0;
float feedforward = 0;
float feedforward_buck = 0;
float tri = 0;                           // triangle carrier, 0 at CTR=0, 1 at CTR=PRD
float Vref = 0;
float kp = 0;

float Iref = 0, Ifb = 0, Ie = 0;
float Ip = 0, Ii = 0;
float I_sum = 0;
float Iki_Ts = 0;
float pifcL = 0;

float Vo_fb = 0, Vo_filiter = 0, Vo_filiter_1 = 0;
float Vc = 0, Vc_1 = 0;
float Vpi = 0, Vpi_1 = 0;
float phase = 0;
int VfbLock = 0;

// === Buck ===
float Vbus_soft = 30;
// Buck bus trim gain. 0 = pure feedforward, which is what main.c does. With this
// 20 kHz triangle PWM a time-domain model went unstable at the 0.0013 used in
// psim_current_pi.c (with or without the one-cycle delay) and was stable at 0.
float Ve = 0, Vkp = 0.0;

float alpha = 0, fc = 20, wc = 2*3.1415926*20;

// carrier / control step counter
int kstep = 0;          // 0 .. Nstep-1, kstep == 0 is CTR=0
int Nstep = 0;          // simulation steps per 50 us, set on the first call

int Q = 0;              // boost arm
int DIS = 0;            // discharge arm (delivers inductor current to the bus)
int Q1 = 0;             // Buck high side
int aligned = 0;        // 0 = original placement, 1 = aligned placement

#define CONTROL_FREQ 20000.0
#define CONTROL_FREQ_OUT 60.0
#define Ts (1.0 / CONTROL_FREQ)
#define Ts_out (1.0 / CONTROL_FREQ_OUT)

#define Ikp 0.1      //  VKp
#define Iki 0.5      //  VKi

void SimulationStep(
        double t, double delt, double *in, double *out,
        int *pnError, char * szErrorMsg,
        void ** reserved_UserData, int reserved_ThreadIndex, void * reserved_AppPtr)
{
    if(Nstep == 0)
    {
        Nstep = (int)(Ts / delt + 0.5);
        if(Nstep < 20) Nstep = 20;
        if(Nstep & 1) Nstep++;          // the triangle needs an even number of steps
        kstep = 0;
    }

if(in[5] > 0)
{
    // 1. voltage outer loop (60 Hz)
    if(theta > 4.71 && theta < 4.73)
    {
        if(VfbLock == 0)
        {
            Vc_1 = Vc;
            Vc = (100 - Vo_filiter_1);
            Vpi_1 = Vpi;
            Vpi = Vpi_1 + (Ikp + Iki*Ts_out)*Vc - Ikp*Vc_1;
        }
        VfbLock = 1;
    }
    else
    {
        VfbLock = 0;
    }

    if(Vpi < 0) Vpi = 0;

    phase = cos(theta);
    Iref = fabs(Vpi * phase);

    // 2. 20 kHz control code, run at CTR=0 exactly as the DSP's ADC interrupt is
    if(kstep == 0)
    {
#if ONE_CYCLE_DELAY
        // shadow-register load: last cycle's result becomes active now
        duty_act      = duty;
        duty_buck_act = duty_buck;
#endif

        Vac = in[0];
        Vbus = in[1];
        Iac = in[2];
        Vo  = in[3];
        Vo_fb = in[3];
        theta = in[4];

        alpha = (wc * 5E-5) / (1 + wc * 5E-5);
        Vo_filiter = Vo_filiter_1 + alpha * (Vo_fb - Vo_filiter_1);
        Vo_filiter_1 = Vo_filiter;

        if(100 < fabs(Vac)) Vref = fabs(Vac) + 40;
        else Vref = 140;

        feedforward = 1 - (fabs(Vac) / Vref);

        float current_Iac = Iac;
        if(Vac < 0) current_Iac = -Iac;
        Ifb = current_Iac;
        Ie = Iref - Ifb;

        // ---------- current loop PI ----------
        pifcL = I_LOOP_K;
        float Vbus_Safe = (Vbus < 10.0) ? 10.0 : Vbus;

        kp     = pifcL / Vbus_Safe;                              // Kp   = K/Vbus
        Iki_Ts = TWO_PI * I_LOOP_FZ * pifcL * Ts / Vbus_Safe;    // Ki*Ts = wz*Kp*Ts
        if(kp < 0) kp = 0;

        I_sum += Iki_Ts * Ie;
        if(I_sum >  I_SUM_LIM) I_sum =  I_SUM_LIM;
        if(I_sum < -I_SUM_LIM) I_sum = -I_SUM_LIM;

        Ip = kp * Ie;
        Ii = I_sum;

        duty_raw = feedforward + Ip + Ii;

        duty = duty_raw;
        if(duty > 0.98) duty = 0.98;
        if(duty < 0) duty = 0;

        I_sum += (duty - duty_raw);
        if(I_sum >  I_SUM_LIM) I_sum =  I_SUM_LIM;
        if(I_sum < -I_SUM_LIM) I_sum = -I_SUM_LIM;
        // --------------------------------------

        Ve = Vref - Vbus;
        feedforward_buck = Vbus_soft / Vref;
        Vbus_soft = Vbus_soft + 0.01;
        if(Vbus_soft > 100) Vbus_soft = 100;
        duty_buck = feedforward_buck - Ve*Vkp;
        if(duty_buck > 0.98) duty_buck = 0.98;
        if(duty_buck < 0) duty_buck = 0;

#if !ONE_CYCLE_DELAY
        duty_act      = duty;
        duty_buck_act = duty_buck;
#endif

        // which placement is in force (only ever changes at CTR=0)
#if PWM_MODE == 0
        aligned = 0;
#elif PWM_MODE == 1
        aligned = 1;
#else
        aligned = (t >= T_SWITCH) ? 1 : 0;
#endif
    }

    // 3. triangle carrier: 0 at CTR=0, 1 at CTR=PRD, back to 0
    {
        int half = Nstep / 2;
        if(kstep < half) tri = (float)kstep / (float)half;
        else             tri = (float)(Nstep - kstep) / (float)half;
    }

    // 4. Buck high side: on while the counter is BELOW the compare value,
    //    i.e. centred on CTR=0 (EPWM3A on the DSP)
    Q1 = (tri < duty_buck_act) ? 1 : 0;

    // 5. PFC arms. DIS = discharge arm (on for 1-d), Q = boost arm (on for d).
    if(aligned || Vac >= 0)
    {
        // discharge arm centred on CTR=0
        DIS = (tri < (1.0f - duty_act)) ? 1 : 0;
    }
    else
    {
        // original DSP, negative half: the BOOST arm (EPWM1A) is the one
        // centred on CTR=0, so the discharge arm ends up centred on CTR=PRD
        DIS = (tri < duty_act) ? 0 : 1;
    }
    Q = 1 - DIS;

    // pin mapping is unchanged from psim_current_pi.c:
    //   out[0] / out[1] = fast leg, out[2] / out[3] = slow leg
    if(Vac < 0)
    {
        out[0] = DIS;
        out[1] = Q;
        out[2] = 1;
        out[3] = 0;
    }
    else
    {
        out[0] = Q;
        out[1] = DIS;
        out[2] = 0;
        out[3] = 1;
    }

    kstep++;
    if(kstep >= Nstep) kstep = 0;
}
    out[4] = Q1;
    out[5] = 1-Q1;
    out[6] = Ie;
    out[7] = Iref;
    out[8] = Ifb;
    out[9] = feedforward;
    out[10] = feedforward_buck;
    out[11] = Vo;
    out[12] = Vo_filiter;
    out[13] = duty;
    out[14] = duty_buck;
    out[15] = VfbLock;
    out[16] = cos(theta);
    out[17] = Vpi;
    out[18] = Vc;
    out[19] = kp;
    out[20] = Vref;
    out[21] = Ip;
    out[22] = Ii;
}

void SimulationBegin(
        const char *szId, int nInputCount, int nOutputCount,
        int nParameterCount, const char ** pszParameters,
        int *pnError, char * szErrorMsg,
        void ** reserved_UserData, int reserved_ThreadIndex, void * reserved_AppPtr)
{
    kstep = 0;
    Nstep = 0;
    Ii = 0;
    Ip = 0;
    I_sum = 0;
    Iki_Ts = 0;
    tri = 0;
    duty = 0;
    duty_buck = 0;
    duty_act = 0;
    duty_buck_act = 0;
    aligned = 0;
}

void SimulationEnd(const char *szId, void ** reserved_UserData, int reserved_ThreadIndex, void * reserved_AppPtr)
{
}
