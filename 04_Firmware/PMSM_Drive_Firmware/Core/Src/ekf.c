
#include "ekf.h"
#include <math.h>
#include <string.h>

#define TWO_PI 6.283185307f

// Normalize electrical angle
static float Normalize_Angle(float theta)
{
    theta = fmodf(theta, TWO_PI);

    if (theta < 0.0f)
        theta += TWO_PI;

    return theta;
}

// EKF initialization
void EKF_Init(EKF_State *ekf)
{
    memset(ekf, 0, sizeof(EKF_State));

    for (int i = 0; i < 4; i++)
    {
        ekf->P[i][i] = 1.0f;
    }
}

// EKF prediction and correction
void EKF_Update(EKF_State *ekf,
                float v_alpha,
                float v_beta,
                float i_alpha,
                float i_beta)
{
    // 1. Previous states
    float ia = ekf->i_alpha;
    float ib = ekf->i_beta;
    float wm = ekf->omega_m;
    float theta = ekf->theta_e;

    float p = EKF_POLE_PAIRS;
    float we = p * wm;
    float s = sinf(theta);
    float c = cosf(theta);
    float a = EKF_TS / EKF_LS;

    // 2. Back-EMF estimation
    float e_alpha = -EKF_PSI * we * s;
    float e_beta  =  EKF_PSI * we * c;

    // 3. State prediction
    float x_pred[4];

    x_pred[0] = ia + a *
        (v_alpha - EKF_RS * ia - e_alpha);

    x_pred[1] = ib + a *
        (v_beta - EKF_RS * ib - e_beta);

    x_pred[2] = wm;

    x_pred[3] = Normalize_Angle(
        theta + EKF_TS * we);

    // 4. State transition Jacobian
    float F[4][4] = {
        {1.0f - a * EKF_RS, 0.0f,
         a * EKF_PSI * p * s,
         a * EKF_PSI * we * c},

        {0.0f, 1.0f - a * EKF_RS,
         -a * EKF_PSI * p * c,
         a * EKF_PSI * we * s},

        {0.0f, 0.0f, 1.0f, 0.0f},

        {0.0f, 0.0f, EKF_TS * p, 1.0f}
    };

    // 5. Process noise covariance
    const float Q[4] = {
        0.0001f,
        0.0001f,
        0.01f,
        0.00001f
    };

    // Measurement noise covariance
    const float R = 0.01f;

    float FP[4][4] = {0};
    float P_pred[4][4] = {0};

    // FP = F * P
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int k = 0; k < 4; k++)
            {
                FP[i][j] += F[i][k] * ekf->P[k][j];
            }
        }
    }

    // 6. Covariance prediction
    // P_pred = F * P * F' + Q
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int k = 0; k < 4; k++)
            {
                P_pred[i][j] += FP[i][k] * F[j][k];
            }

            if (i == j)
            {
                P_pred[i][j] += Q[i];
            }
        }
    }

    // 7. Measurement innovation
    float y[2];

    y[0] = i_alpha - x_pred[0];
    y[1] = i_beta  - x_pred[1];

    // 8. Innovation covariance
    // S = H * P_pred * H' + R
    float S00 = P_pred[0][0] + R;
    float S01 = P_pred[0][1];
    float S10 = P_pred[1][0];
    float S11 = P_pred[1][1] + R;

    float det = S00 * S11 - S01 * S10;

    // Numerical validity check
    if (!isfinite(det) || det <= 1e-12f)
    {
        return;
    }

    // 9. Inverse of innovation covariance
    float invS[2][2] = {
        { S11 / det, -S01 / det},
        {-S10 / det,  S00 / det}
    };

    // 10. Kalman gain
    float K[4][2] = {0};

    for (int i = 0; i < 4; i++)
    {
        K[i][0] =
            P_pred[i][0] * invS[0][0] +
            P_pred[i][1] * invS[1][0];

        K[i][1] =
            P_pred[i][0] * invS[0][1] +
            P_pred[i][1] * invS[1][1];
    }

    // 11. State correction
    for (int i = 0; i < 4; i++)
    {
        x_pred[i] += K[i][0] * y[0]
                   + K[i][1] * y[1];
    }

    // 12. Joseph covariance update
    float A[4][4] = {0};
    float AP[4][4] = {0};
    float P_new[4][4] = {0};

    // A = I - K * H
    for (int i = 0; i < 4; i++)
    {
        A[i][i] = 1.0f;

        A[i][0] -= K[i][0];
        A[i][1] -= K[i][1];
    }

    // AP = A * P_pred
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int k = 0; k < 4; k++)
            {
                AP[i][j] += A[i][k] * P_pred[k][j];
            }
        }
    }

    // P_new = A * P_pred * A' + K * R * K'
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int k = 0; k < 4; k++)
            {
                P_new[i][j] += AP[i][k] * A[j][k];
            }

            P_new[i][j] += R *
                (K[i][0] * K[j][0] +
                 K[i][1] * K[j][1]);
        }
    }

    // Maintain covariance symmetry
    for (int i = 0; i < 4; i++)
    {
        for (int j = i + 1; j < 4; j++)
        {
            float avg = 0.5f *
                (P_new[i][j] + P_new[j][i]);

            P_new[i][j] = avg;
            P_new[j][i] = avg;
        }
    }

    // 13. Save corrected states
    ekf->i_alpha = x_pred[0];
    ekf->i_beta  = x_pred[1];
    ekf->omega_m = x_pred[2];
    ekf->theta_e = Normalize_Angle(x_pred[3]);

    // Save corrected covariance
    memcpy(ekf->P, P_new, sizeof(P_new));
}

