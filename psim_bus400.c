#include <Stdlib.h>
#include <String.h>
#include <math.h>
#include <Psim.h>

//======================================================================
// psim_bus400.c  -  fixed 400 V bus version, 115 V input, 100 V output
//
// Same topology and same small (10 uF) bus capacitor as the other psim_*.c
// files: totem-pole PFC -> 10 uF bus -> synchronous Buck -> 2200 uF -> load.
// The bus no longer follows |vac| + 40 V; it is held at a fixed VBUS_REF.
//
// Who sets the bus voltage: nobody regulates it directly. The synchronous
// Buck is bidirectional, so with a fixed duty D it is a dc transformer:
//       Vbus = Vo / D ,   D = Vo* / VBUS_REF
// The PFC voltage loop holds Vo at Vo*, and that puts the bus at VBUS_REF.
// Vo carries a +-4 % 120 Hz ripple by design (Co is the energy buffer), so
// expect about +-14 V of 120 Hz on a 400 V bus.
//
// What is different from psim_pwm_alignment.c, and why:
//
//   1. Vref is the constant VBUS_REF.
//
//   2. The Buck is pure feedforward (BUCK_VKP = 0), as in main.c. The static
//      gain of a bus trim loop is Vkp * Vbus^2 / Vo, which is 4x larger at
//      400 V than at 200 V for the same Vkp, and a 20 kHz-sampled time-domain
//      model went unstable with Vkp = 0.0013 while it was stable with 0.
//
//   3. The PFC voltage loop aims at the SAME soft-started target the Buck
//      uses (Vo_soft), not at a fixed 100 V. During the ramp D = Vo_soft/400
//      is small; if the PFC were already pushing Vo towards 100 V the bus
//      would sit at Vo/D, far above 400 V. The model peaked at 804 V with a
//      fixed 100 V target and at 410 V with the shared target. main.c does
//      the same thing (Vout_ref = Vout_soft).
//
//   4. A latched over-voltage trip (VBUS_TRIP) turns every gate off.
//
// PWM is the aligned 20 kHz triangle scheme: the PFC discharge arm (1-d) and
// the Buck high side are both centred on CTR=0, and a duty computed at one
// CTR=0 is used from the next CTR=0 (DSP shadow load).
//
// Circuit values this was checked with (time-domain model, not PSIM):
//   Vin 115 Vrms 60 Hz, L1 = 1.566 mH, Cbus = 10 uF (>= 450 V film),
//   Co = 2200 uF, load 14.3 ohm (700 W at 100 V), Lb = 375 uH.
//   Lb = 75 uH also runs, but its ripple is 50 A p-p at this bus voltage:
//       dI = (Vbus - Vo) * D * Ts / Lb
//   Expected with Lb = 375 uH: Vo about 99 V +-4 V, Vbus about 399 V
//   (388..414), 20 kHz bus ripple 12..15 V p-p, line-current THD about 4 %,
//   Lb peak 19 A, start-up bus peak about 410 V.
//   The current loop was stable in that model from K = 7 up to at least 14:
//   the bus resonance D/(2*pi*sqrt(Lb*Cbus)) drops to 650 Hz here, well below
//   the 3.3 kHz where the delayed current loop starts to add negative damping.
//
// Use a fixed time step that divides 50 us into an EVEN number of steps:
// 0.5 us (100 steps) at least, 0.1 us (500 steps) preferably.
//======================================================================

#define VBUS_REF        400.0    // fixed bus reference [V]
#define VO_TARGET       100.0    // final output voltage [V]
#define VO_SOFT_START   30.0     // soft-start seed [V]
#define VO_SOFT_STEP    0.01     // [V per 20 kHz cycle] -> 200 V/s, 0.35 s to reach 100 V
#define VBUS_TRIP       480.0    // latched over-voltage trip [V]
#define BUCK_VKP        0.0      // Buck bus trim gain. Leave at 0 - see note 2 above.

// 1 = a duty computed at one CTR=0 takes effect at the next CTR=0 (DSP shadow load)
#define ONE_CYCLE_DELAY 1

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
float Vref = VBUS_REF;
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
float Vo_soft = VO_SOFT_START;   // shared soft-started output target (Buck feedforward AND PFC voltage loop)
float Ve = 0;

float alpha = 0, fc = 20, wc = 2*3.1415926*20;

// carrier / control step counter
int kstep = 0;          // 0 .. Nstep-1, kstep == 0 is CTR=0
int Nstep = 0;          // simulation steps per 50 us, set on the first call

int Q = 0;              // boost arm
int DIS = 0;            // discharge arm (delivers inductor current to the bus)
int Q1 = 0;             // Buck high side
int trip = 0;           // latched over-voltage trip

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
    // 1. voltage outer loop (60 Hz). Target is the soft-started Vo_soft, not a fixed 100 V.
    if(theta > 4.71 && theta < 4.73)
    {
        if(VfbLock == 0)
        {
            Vc_1 = Vc;
            Vc = (Vo_soft - Vo_filiter_1);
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

        if(Vbus > VBUS_TRIP) trip = 1;

        alpha = (wc * 5E-5) / (1 + wc * 5E-5);
        Vo_filiter = Vo_filiter_1 + alpha * (Vo_fb - Vo_filiter_1);
        Vo_filiter_1 = Vo_filiter;

        Vref = VBUS_REF;                               // fixed bus reference

        feedforward = 1 - (fabs(Vac) / Vref);          // boost duty for a 400 V bus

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

        // ---------- Buck: dc transformer, D = Vo_soft / Vref ----------
        Ve = Vref - Vbus;
        feedforward_buck = Vo_soft / Vref;
        Vo_soft = Vo_soft + VO_SOFT_STEP;
        if(Vo_soft > VO_TARGET) Vo_soft = VO_TARGET;
        duty_buck = feedforward_buck - Ve*BUCK_VKP;
        if(duty_buck > 0.98) duty_buck = 0.98;
        if(duty_buck < 0) duty_buck = 0;

#if !ONE_CYCLE_DELAY
        duty_act      = duty;
        duty_buck_act = duty_buck;
#endif
    }

    // 3. triangle carrier: 0 at CTR=0, 1 at CTR=PRD, back to 0
    {
        int half = Nstep / 2;
        if(kstep < half) tri = (float)kstep / (float)half;
        else             tri = (float)(Nstep - kstep) / (float)half;
    }

    // 4. Buck high side and PFC discharge arm, both centred on CTR=0
    Q1  = (tri < duty_buck_act) ? 1 : 0;
    DIS = (tri < (1.0f - duty_act)) ? 1 : 0;
    Q   = 1 - DIS;

    if(trip)
    {
        // latched over-voltage: every gate off
        out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 0;
        Q1 = 0;
    }
    else if(Vac < 0)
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
    out[5] = trip ? 0 : (1-Q1);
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
    Vo_soft = VO_SOFT_START;
    Vpi = 0;
    Vc = 0;
    trip = 0;
}

void SimulationEnd(const char *szId, void ** reserved_UserData, int reserved_ThreadIndex, void * reserved_AppPtr)
{
}
