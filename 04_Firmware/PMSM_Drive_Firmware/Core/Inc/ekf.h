#ifndef EKF_H
#define EKF_H

#define EKF_TS 0.00005f
#define EKF_RS 0.5f
#define EKF_LS 0.0015f
#define EKF_PSI 0.018f
#define EKF_POLE_PAIRS 4.0f

typedef struct
{
    float i_alpha;
    float i_beta;
    float omega_m;
    float theta_e;

    float P[4][4];

} EKF_State;

void EKF_Init(EKF_State *ekf);

void EKF_Update(EKF_State *ekf,
                float v_alpha,
                float v_beta,
                float i_alpha,
                float i_beta);
#endif
