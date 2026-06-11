#include "attitude_eskf.h"
#include <math.h>
#include <string.h>

#define P_INIT_ATT  0.1f
#define P_INIT_POS  0.5f
#define P_INIT_VEL  0.5f
#define P_INIT_BIAS 0.02f

static void quat_mult(const float a[4], const float b[4], float out[4])
{
    out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

static void quat_from_angvec(float ax, float ay, float az, float q[4])
{
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm < 1e-10f) { q[0]=1.0f; q[1]=0.0f; q[2]=0.0f; q[3]=0.0f; return; }
    float half = 0.5f * norm;
    float s = sinf(half) / norm;
    q[0] = cosf(half);
    q[1] = ax * s;
    q[2] = ay * s;
    q[3] = az * s;
}

static void skew3(const float v[3], float S[3][3])
{
    S[0][0] = 0.0f;   S[0][1] = -v[2]; S[0][2] =  v[1];
    S[1][0] =  v[2];  S[1][1] = 0.0f;  S[1][2] = -v[0];
    S[2][0] = -v[1];  S[2][1] =  v[0]; S[2][2] = 0.0f;
}

static void symmetrize_cov(float P[ESKF_DIM][ESKF_DIM])
{
    for (int i = 0; i < ESKF_DIM; i++) {
        if (P[i][i] < 1e-12f) P[i][i] = 1e-12f;
        for (int j = i + 1; j < ESKF_DIM; j++) {
            float avg = (P[i][j] + P[j][i]) * 0.5f;
            P[i][j] = avg;
            P[j][i] = avg;
        }
    }
}

static void mat3x3_inv(const float S[3][3], float Si[3][3], float *det_out)
{
    float det = S[0][0]*(S[1][1]*S[2][2] - S[1][2]*S[2][1])
              - S[0][1]*(S[1][0]*S[2][2] - S[1][2]*S[2][0])
              + S[0][2]*(S[1][0]*S[2][1] - S[1][1]*S[2][0]);
    if (det_out) *det_out = det;

    if (fabsf(det) < 1e-12f) {
        for (int i=0;i<3;i++) for(int j=0;j<3;j++) Si[i][j] = (i==j)?1.0f:0.0f;
        return;
    }
    float inv = 1.0f / det;
    Si[0][0] = (S[1][1]*S[2][2] - S[1][2]*S[2][1]) * inv;
    Si[0][1] = (S[0][2]*S[2][1] - S[0][1]*S[2][2]) * inv;
    Si[0][2] = (S[0][1]*S[1][2] - S[0][2]*S[1][1]) * inv;
    Si[1][0] = Si[0][1];
    Si[1][1] = (S[0][0]*S[2][2] - S[0][2]*S[2][0]) * inv;
    Si[1][2] = (S[0][2]*S[1][0] - S[0][0]*S[1][2]) * inv;
    Si[2][0] = Si[0][2];
    Si[2][1] = Si[1][2];
    Si[2][2] = (S[0][0]*S[1][1] - S[0][1]*S[1][0]) * inv;
}

static void rotation_matrix(const float q[4], float R[3][3])
{
    float q0=q[0], q1=q[1], q2=q[2], q3=q[3];
    R[0][0] = q0*q0+q1*q1-q2*q2-q3*q3;
    R[0][1] = 2.0f*(q1*q2 - q0*q3);
    R[0][2] = 2.0f*(q1*q3 + q0*q2);
    R[1][0] = 2.0f*(q1*q2 + q0*q3);
    R[1][1] = q0*q0-q1*q1+q2*q2-q3*q3;
    R[1][2] = 2.0f*(q2*q3 - q0*q1);
    R[2][0] = 2.0f*(q1*q3 - q0*q2);
    R[2][1] = 2.0f*(q2*q3 + q0*q1);
    R[2][2] = q0*q0-q1*q1-q2*q2+q3*q3;
}

static void nom_quat_inject(float q[4], float dtx, float dty, float dtz)
{
    float dq[4];
    quat_from_angvec(dtx, dty, dtz, dq);
    float tmp[4];
    quat_mult(q, dq, tmp);
    float norm = sqrtf(tmp[0]*tmp[0]+tmp[1]*tmp[1]+tmp[2]*tmp[2]+tmp[3]*tmp[3]);
    if (norm > 1e-6f) { float inv=1.0f/norm; for(int i=0;i<4;i++) q[i]=tmp[i]*inv; }
}

void eskf_init(attitude_eskf_t *f)
{
    f->q[0] = 1.0f; f->q[1] = 0.0f; f->q[2] = 0.0f; f->q[3] = 0.0f;
    f->z = 0.0f;
    f->vz = 0.0f;
    f->a_bias = 0.0f;

    for (int i=0;i<ESKF_DIM;i++)
        for (int j=0;j<ESKF_DIM;j++)
            f->P[i][j] = (i==j) ? 1.0f : 0.0f;

    f->P[0][0] = P_INIT_ATT; f->P[1][1] = P_INIT_ATT; f->P[2][2] = P_INIT_ATT;
    f->P[3][3] = P_INIT_POS; f->P[4][4] = P_INIT_VEL; f->P[5][5] = P_INIT_BIAS;

    f->gyro_bias[0] = 0.0f; f->gyro_bias[1] = 0.0f; f->gyro_bias[2] = 0.0f;
    f->gyro_noise = 0.05f;
    f->acc_noise  = 1.47f;
    f->baro_noise = 0.5f;
    f->bias_rw    = 0.001f;
    f->g_ref      = 9.80665f;
    f->initialized = true;
}

void eskf_set_gyro_bias(attitude_eskf_t *f, float bx, float by, float bz)
{
    f->gyro_bias[0] = bx; f->gyro_bias[1] = by; f->gyro_bias[2] = bz;
}

void eskf_predict(attitude_eskf_t *f,
    float gx, float gy, float gz,
    float ax, float ay, float az, float dt)
{
    float wx = gx - f->gyro_bias[0];
    float wy = gy - f->gyro_bias[1];
    float wz = gz - f->gyro_bias[2];

    float dq[4];
    quat_from_angvec(wx*dt, wy*dt, wz*dt, dq);
    float tmp[4];
    quat_mult(f->q, dq, tmp);
    float qnorm = sqrtf(tmp[0]*tmp[0]+tmp[1]*tmp[1]+tmp[2]*tmp[2]+tmp[3]*tmp[3]);
    if (qnorm > 1e-6f) { float inv=1.0f/qnorm; for(int i=0;i<4;i++) f->q[i]=tmp[i]*inv; }

    float R[3][3];
    rotation_matrix(f->q, R);

    float a_n_z = R[2][0]*ax + R[2][1]*ay + R[2][2]*az;

    float a_linear = a_n_z - f->g_ref - f->a_bias;
    f->z  += f->vz * dt + 0.5f * a_linear * dt * dt;
    f->vz += a_linear * dt;

    /* Error-state is body-frame (q_true = q (X) dq, left injection), so the
       attitude transition Jacobian uses the BODY-frame angular rate, not R*w. */
    float wb[3] = {wx, wy, wz};
    float Wx[3][3];
    skew3(wb, Wx);

    /* d(a_n)/d(dtheta) = -R [a_body]x  (body-frame error). We need its z-row
       for the vz state: d(vz_dot)/d(dtheta) = (-R [a_body]x)[2][:]. */
    float ab[3] = {ax, ay, az};
    float Sa[3][3];
    skew3(ab, Sa);          /* [a_body]x */
    /* row2 of (-R * Sa) */
    float H_a_x = -(R[2][0]*Sa[0][0] + R[2][1]*Sa[1][0] + R[2][2]*Sa[2][0]);
    float H_a_y = -(R[2][0]*Sa[0][1] + R[2][1]*Sa[1][1] + R[2][2]*Sa[2][1]);
    float H_a_z = -(R[2][0]*Sa[0][2] + R[2][1]*Sa[1][2] + R[2][2]*Sa[2][2]);

    float F[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) F[i][j]=0.0f;

    for (int i=0;i<3;i++) for(int j=0;j<3;j++) F[i][j] = -Wx[i][j] * dt;

    F[3][4] = dt;

    F[4][0] = H_a_x * dt;
    F[4][1] = H_a_y * dt;
    F[4][2] = H_a_z * dt;
    F[4][5] = -dt;

    for (int i=0;i<ESKF_DIM;i++) F[i][i] += 1.0f;

    float Fd[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) Fd[i][j]=F[i][j];

    float FdP[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        FdP[i][j]=0; for(int k=0;k<ESKF_DIM;k++) FdP[i][j]+=Fd[i][k]*f->P[k][j];
    }

    float gyro_Q  = f->gyro_noise * f->gyro_noise * dt;
    float acc_Q   = f->acc_noise  * f->acc_noise  * dt;
    float bias_Q  = f->bias_rw    * f->bias_rw    * dt;

    float Pnew[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        Pnew[i][j] = 0;
        for (int k=0;k<ESKF_DIM;k++) Pnew[i][j] += FdP[i][k] * Fd[j][k];
    }

    Pnew[0][0] += gyro_Q; Pnew[1][1] += gyro_Q; Pnew[2][2] += gyro_Q;
    Pnew[4][4] += acc_Q;
    Pnew[5][5] += bias_Q;

    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) f->P[i][j] = Pnew[i][j];
}

void eskf_update_accel(attitude_eskf_t *f,
    float ax, float ay, float az, float R_noise)
{
    float q0=f->q[0], q1=f->q[1], q2=f->q[2], q3=f->q[3];

    float gx_pred = f->g_ref * 2.0f*(q1*q3 - q0*q2);
    float gy_pred = f->g_ref * 2.0f*(q2*q3 + q0*q1);
    float gz_pred = f->g_ref * (q0*q0 - q1*q1 - q2*q2 + q3*q3);

    float y[3] = {ax - gx_pred, ay - gy_pred, az - gz_pred};

    float Ha[3][3];
    skew3((float[3]){gx_pred, gy_pred, gz_pred}, Ha);

    float H[3][ESKF_DIM];
    for (int i=0;i<3;i++) {
        for (int j=0;j<3;j++) H[i][j] = Ha[i][j];
        for (int j=3;j<ESKF_DIM;j++) H[i][j] = 0.0f;
    }

    float HP[3][ESKF_DIM];
    for (int i=0;i<3;i++) for(int j=0;j<ESKF_DIM;j++) {
        HP[i][j]=0; for(int k=0;k<ESKF_DIM;k++) HP[i][j] += H[i][k] * f->P[k][j];
    }

    float S[3][3];
    for (int i=0;i<3;i++) for(int j=0;j<3;j++) {
        S[i][j] = (i==j) ? R_noise : 0.0f;
        for (int k=0;k<ESKF_DIM;k++) S[i][j] += HP[i][k] * H[j][k];
    }

    float det;
    float Si[3][3];
    mat3x3_inv(S, Si, &det);
    if (fabsf(det) < 1e-12f) return;

    float PHT[ESKF_DIM][3];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<3;j++) {
        PHT[i][j]=0; for(int k=0;k<ESKF_DIM;k++) PHT[i][j] += f->P[i][k] * H[j][k];
    }

    float K[ESKF_DIM][3];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<3;j++) {
        K[i][j]=0; for(int k=0;k<3;k++) K[i][j] += PHT[i][k] * Si[k][j];
    }

    float dx[ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) {
        dx[i]=0; for(int j=0;j<3;j++) dx[i] += K[i][j] * y[j];
    }

    nom_quat_inject(f->q, dx[0], dx[1], dx[2]);
    f->z      += dx[3];
    f->vz     += dx[4];
    f->a_bias += dx[5];

    float IKH[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        float kh = 0.0f;
        for(int k=0;k<3;k++) kh += K[i][k] * H[k][j];
        IKH[i][j] = ((i == j) ? 1.0f : 0.0f) - kh;
    }

    float tmp[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        tmp[i][j]=0; for(int k=0;k<ESKF_DIM;k++) tmp[i][j] += IKH[i][k] * f->P[k][j];
    }

    float newP[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        newP[i][j]=0; for(int k=0;k<ESKF_DIM;k++) newP[i][j] += tmp[i][k] * IKH[j][k];
        for (int k=0;k<3;k++) newP[i][j] += K[i][k] * R_noise * K[j][k];
    }

    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) f->P[i][j] = newP[i][j];
    symmetrize_cov(f->P);
}

void eskf_update_baro(attitude_eskf_t *f, float z_baro, float R_noise)
{
    float y = z_baro - f->z;

    float H[ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) H[i] = 0.0f;
    H[3] = 1.0f;

    float HP[ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) {
        HP[i]=0; for(int k=0;k<ESKF_DIM;k++) HP[i] += H[k] * f->P[k][i];
    }

    float S = R_noise;
    for (int k=0;k<ESKF_DIM;k++) S += HP[k] * H[k];

    if (S < 1e-12f) return;

    float K[ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) K[i] = HP[i] / S;

    float dx[ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) dx[i] = K[i] * y;

    nom_quat_inject(f->q, dx[0], dx[1], dx[2]);
    f->z      += dx[3];
    f->vz     += dx[4];
    f->a_bias += dx[5];

    float IKH[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        IKH[i][j] = ((i == j) ? 1.0f : 0.0f) - K[i] * H[j];
    }

    float tmp[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        tmp[i][j]=0; for(int k=0;k<ESKF_DIM;k++) tmp[i][j] += IKH[i][k] * f->P[k][j];
    }

    float newP[ESKF_DIM][ESKF_DIM];
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) {
        newP[i][j]=0; for(int k=0;k<ESKF_DIM;k++) newP[i][j] += tmp[i][k] * IKH[j][k];
        newP[i][j] += K[i] * R_noise * K[j];
    }
    for (int i=0;i<ESKF_DIM;i++) for(int j=0;j<ESKF_DIM;j++) f->P[i][j] = newP[i][j];
    symmetrize_cov(f->P);
}

void eskf_update_zupt(attitude_eskf_t *f, float R_noise)
{
    float y = 0.0f - f->vz;

    float H[ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) H[i] = 0.0f;
    H[4] = 1.0f;

    float HP[ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) {
        HP[i] = 0;
        for (int k = 0; k < ESKF_DIM; k++) HP[i] += H[k] * f->P[k][i];
    }

    float S = R_noise;
    for (int k = 0; k < ESKF_DIM; k++) S += HP[k] * H[k];

    if (S < 1e-12f) return;

    float K[ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) K[i] = HP[i] / S;

    float dx[ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) dx[i] = K[i] * y;

    nom_quat_inject(f->q, dx[0], dx[1], dx[2]);
    f->z      += dx[3];
    f->vz     += dx[4];
    f->a_bias += dx[5];

    float IKH[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) for (int j = 0; j < ESKF_DIM; j++) {
        IKH[i][j] = ((i == j) ? 1.0f : 0.0f) - K[i] * H[j];
    }

    float tmp[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) for (int j = 0; j < ESKF_DIM; j++) {
        tmp[i][j]=0; for(int k=0;k<ESKF_DIM;k++) tmp[i][j] += IKH[i][k] * f->P[k][j];
    }

    float newP[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++) for (int j = 0; j < ESKF_DIM; j++) {
        newP[i][j]=0; for(int k=0;k<ESKF_DIM;k++) newP[i][j] += tmp[i][k] * IKH[j][k];
        newP[i][j] += K[i] * R_noise * K[j];
    }
    for (int i = 0; i < ESKF_DIM; i++) for (int j = 0; j < ESKF_DIM; j++) f->P[i][j] = newP[i][j];
    symmetrize_cov(f->P);
}

void eskf_get_euler(const attitude_eskf_t *f, float *roll, float *pitch, float *yaw)
{
    float q0=f->q[0], q1=f->q[1], q2=f->q[2], q3=f->q[3];

    float sin_p = 2.0f*(q0*q2 - q1*q3);
    if (sin_p > 1.0f) sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;
    float cos_p_abs = sqrtf(1.0f - sin_p*sin_p);
    float cos_p_sign = (q0*q0 - q1*q1 - q2*q2 + q3*q3 >= 0.0f) ? 1.0f : -1.0f;
    *pitch = atan2f(sin_p, cos_p_sign * cos_p_abs);

    *roll  = atan2f(2.0f*(q2*q3 + q0*q1), q0*q0 - q1*q1 - q2*q2 + q3*q3);
    *yaw   = atan2f(2.0f*(q1*q2 + q0*q3), q0*q0 + q1*q1 - q2*q2 - q3*q3);
}

float eskf_get_tilt(const attitude_eskf_t *f)
{
    float q0=f->q[0], q1=f->q[1], q2=f->q[2], q3=f->q[3];
    float cos_tilt = q0*q0 - q1*q1 - q2*q2 + q3*q3;
    if (cos_tilt > 1.0f) cos_tilt = 1.0f;
    if (cos_tilt < -1.0f) cos_tilt = -1.0f;
    return acosf(cos_tilt) * 57.29578f;
}

float eskf_get_az_earth(const attitude_eskf_t *f, float ax, float ay, float az)
{
    float R[3][3];
    rotation_matrix(f->q, R);
    float a_n_z = R[2][0]*ax + R[2][1]*ay + R[2][2]*az;
    return a_n_z - f->g_ref;
}
