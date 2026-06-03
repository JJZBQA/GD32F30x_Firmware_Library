/*
 * 四元数姿态 EKF (扩展卡尔曼滤波器)
 *
 * 坐标系定义:
 *   导航系(n): X=前 Y=右 Z=上 (ENU-like, 重力反作用力方向)
 *   机体系(b): X=前 Y=右 Z=上 (传感器PCB安装方向)
 *   四元数 q:  把向量从导航系旋转到机体系  v_b = q ⊗ v_n ⊗ q*
 *   初始姿态:   q = [1, 0, 0, 0] 时 机体系 = 导航系 (PCB 水平放置)
 *
 * EKF 两步:
 *   1. Predict:  陀螺仪角速度 → 四元数一阶积分  + 协方差传播
 *   2. Update:   加速度计重力方向 → 卡尔曼修正
 *
 * 四元数右乘矩阵 R(q_w):
 *   q_new = q ⊗ [1, wx/2, wy/2, wz/2]  (机体系角速度)
 *   ┌                        ┐
 *   │ 1   -wx  -wy  -wz │
 *   │ wx   1    wz   -wy │  dt/2 省略, wx = ωx·dt/2
 *   │ wy  -wz    1    wx │
 *   │ wz   wy   -wx   1  │
 *   └                        ┘
 */

#include "attitude_ekf.h"
#include <math.h>
#include <string.h>

void attitude_ekf_init(attitude_ekf_t *ekf)
{
    ekf->q[0] = 1.0f;
    ekf->q[1] = 0.0f;
    ekf->q[2] = 0.0f;
    ekf->q[3] = 0.0f;

    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            ekf->P[i][j] = (i == j) ? 0.1f : 0.0f;

    float acc_var = ekf->acc_noise_std * ekf->acc_noise_std;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            ekf->R[i][j] = (i == j) ? acc_var : 0.0f;

    ekf->gyro_bias[0] = 0.0f;
    ekf->gyro_bias[1] = 0.0f;
    ekf->gyro_bias[2] = 0.0f;

    ekf->initialized = true;
}

void attitude_ekf_set_gyro_bias(attitude_ekf_t *ekf, float bx, float by, float bz)
{
    ekf->gyro_bias[0] = bx;
    ekf->gyro_bias[1] = by;
    ekf->gyro_bias[2] = bz;
}

/*
 * Predict: 陀螺仪积分 + 协方差传播
 *
 * 输入:   gx,gy,gz  机体系角速度 (rad/s, 已去偏置)
 *          dt        时间步长 (s)
 * 输出:   更新 ekf->q 和 ekf->P
 *
 * 步骤:
 *   1. q_new = F · q_k          (四元数一阶积分)
 *   2. normalize(q_new)         (防止模长漂移)
 *   3. P = F·P·F^T + Q          (协方差传播, Q = 0.25·dt²·σ_gyro²)
 */
void attitude_ekf_predict(attitude_ekf_t *ekf, float gx, float gy, float gz, float dt)
{
    float wx = gx - ekf->gyro_bias[0];
    float wy = gy - ekf->gyro_bias[1];
    float wz = gz - ekf->gyro_bias[2];

    float dth = 0.5f * dt;

    // 右乘矩阵 F = R([1, wx·dth, wy·dth, wz·dth])
    // q_new = q ⊗ q_ω  (机体系旋转, 右乘)
    float F[4][4] = {
        {1.0f,    -wx*dth, -wy*dth, -wz*dth},
        { wx*dth,  1.0f,    wz*dth, -wy*dth},
        { wy*dth, -wz*dth,  1.0f,    wx*dth},
        { wz*dth,  wy*dth, -wx*dth,  1.0f}
    };

    // q_new = F · q (矩阵向量乘)
    float q_new[4];
    for (int i = 0; i < 4; i++) {
        q_new[i] = 0;
        for (int j = 0; j < 4; j++)
            q_new[i] += F[i][j] * ekf->q[j];
    }

    // 归一化: 一阶积分轻微破坏模长, 每帧修正
    float norm = sqrtf(q_new[0]*q_new[0] + q_new[1]*q_new[1] +
                       q_new[2]*q_new[2] + q_new[3]*q_new[3]);
    if (norm > 1e-6f) {
        float inv = 1.0f / norm;
        for (int i = 0; i < 4; i++)
            ekf->q[i] = q_new[i] * inv;
    }

    // 过程噪声 Q = 0.25·dt²·σ²  (角速度噪声 → 四元数不确定度)
    float q_noise = 0.25f * dt * dt * ekf->gyro_noise_std * ekf->gyro_noise_std;

    // temp = F · P
    float temp[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            temp[i][j] = 0;
            for (int k = 0; k < 4; k++)
                temp[i][j] += F[i][k] * ekf->P[k][j];
        }

    // P = temp · F^T + Q
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            ekf->P[i][j] = (i == j) ? q_noise : 0.0f;
            for (int k = 0; k < 4; k++)
                ekf->P[i][j] += temp[i][k] * F[j][k];
        }
}

/*
 * Update: 加速度计修正 (固定噪声)
 *
 * 测量模型 h(q): 导航系 [0,0,1] 旋转到机体系 = 重力反作用力方向
 *   h(q) = [ 2(q1·q3 - q0·q2),    ← gx
 *            2(q2·q3 + q0·q1),    ← gy
 *            q0² - q1² - q2² + q3² ] ← gz
 *
 * 雅可比 H = ∂h/∂q (3×4):
 *   ┌                            ┐
 *   │ -2q2   2q3  -2q0   2q1 │
 *   │  2q1   2q0   2q3   2q2 │
 *   │  2q0  -2q1  -2q2   2q3 │
 *   └                            ┘
 *
 * 步骤:
 *   1. y  = acc - h(q)            (新息: 测量 - 预测)
 *   2. S  = H·P·H^T + R           (新息协方差)
 *   3. K  = P·H^T · S^{-1}        (卡尔曼增益 4×3)
 *   4. q += K·y                    (状态修正)
 *   5. normalize(q)
 *   6. P  = (I - K·H)·P           (协方差修正: Joseph form)
 */
int attitude_ekf_update_acc(attitude_ekf_t *ekf, float ax, float ay, float az)
{
    float q0 = ekf->q[0], q1 = ekf->q[1], q2 = ekf->q[2], q3 = ekf->q[3];

    // 重力预测 h(q)
    float gx = 2.0f * (q1*q3 - q0*q2);
    float gy = 2.0f * (q2*q3 + q0*q1);
    float gz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

    // 新息 y = z - h(q)
    float y[3] = {ax - gx, ay - gy, az - gz};

    // 雅可比 H (3×4)
    float H[3][4] = {
        {-2.0f*q2,  2.0f*q3, -2.0f*q0,  2.0f*q1},
        { 2.0f*q1,  2.0f*q0,  2.0f*q3,  2.0f*q2},
        { 2.0f*q0, -2.0f*q1, -2.0f*q2,  2.0f*q3}
    };

    // HP = H · P (3×4)
    float HP[3][4];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 4; j++) {
            HP[i][j] = 0;
            for (int k = 0; k < 4; k++)
                HP[i][j] += H[i][k] * ekf->P[k][j];
        }

    // S = HP · H^T + R (3×3)
    float S[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            S[i][j] = ekf->R[i][j];
            for (int k = 0; k < 4; k++)
                S[i][j] += HP[i][k] * H[j][k];
        }

    // S^{-1} — 3×3 矩阵求逆 (解析式, 比高斯消元快)
    float det = S[0][0] * (S[1][1]*S[2][2] - S[1][2]*S[2][1])
              - S[0][1] * (S[1][0]*S[2][2] - S[1][2]*S[2][0])
              + S[0][2] * (S[1][0]*S[2][1] - S[1][1]*S[2][0]);

    if (fabsf(det) < 1e-12f)
        return -1;

    float inv_det = 1.0f / det;
    float Sinv[3][3];
    Sinv[0][0] = (S[1][1]*S[2][2] - S[1][2]*S[2][1]) * inv_det;
    Sinv[0][1] = (S[0][2]*S[2][1] - S[0][1]*S[2][2]) * inv_det;
    Sinv[0][2] = (S[0][1]*S[1][2] - S[0][2]*S[1][1]) * inv_det;
    Sinv[1][0] = Sinv[0][1];
    Sinv[1][1] = (S[0][0]*S[2][2] - S[0][2]*S[2][0]) * inv_det;
    Sinv[1][2] = (S[0][2]*S[1][0] - S[0][0]*S[1][2]) * inv_det;
    Sinv[2][0] = Sinv[0][2];
    Sinv[2][1] = Sinv[1][2];
    Sinv[2][2] = (S[0][0]*S[1][1] - S[0][1]*S[1][0]) * inv_det;

    // PHT = P · H^T (4×3)
    float PHT[4][3];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) {
            PHT[i][j] = 0;
            for (int k = 0; k < 4; k++)
                PHT[i][j] += ekf->P[i][k] * H[j][k];
        }

    // K = PHT · S^{-1} (4×3)
    float K[4][3];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0;
            for (int k = 0; k < 3; k++)
                K[i][j] += PHT[i][k] * Sinv[k][j];
        }

    // q += K · y
    for (int i = 0; i < 4; i++) {
        float dq = 0;
        for (int j = 0; j < 3; j++)
            dq += K[i][j] * y[j];
        ekf->q[i] += dq;
    }

    float norm = sqrtf(ekf->q[0]*ekf->q[0] + ekf->q[1]*ekf->q[1] +
                       ekf->q[2]*ekf->q[2] + ekf->q[3]*ekf->q[3]);
    if (norm > 1e-6f) {
        float inv = 1.0f / norm;
        for (int i = 0; i < 4; i++)
            ekf->q[i] *= inv;
    }

    // P = (I - K·H)·P  (Joseph form: 保证对称正定)
    float newP[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            newP[i][j] = ekf->P[i][j];
            for (int k = 0; k < 4; k++) {
                float kh_sum = 0;
                for (int l = 0; l < 3; l++)
                    kh_sum += K[i][l] * H[l][k];
                newP[i][j] -= kh_sum * ekf->P[k][j];
            }
        }

    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            ekf->P[i][j] = newP[i][j];

    for (int i = 0; i < 4; i++)
        for (int j = i + 1; j < 4; j++) {
            float avg = (ekf->P[i][j] + ekf->P[j][i]) * 0.5f;
            ekf->P[i][j] = avg;
            ekf->P[j][i] = avg;
        }

    return 0;
}

/*
 * Update: 加速度计修正 (自适应噪声)
 *
 * 与 update_acc 完全相同, 区别是 R 矩阵根据参数动态构建:
 *   R = acc_noise_std² · I
 *
 * 使用场景: 快速转动时传入更大的 acc_noise_std,
 *          让 EKF 减少对加速度计的信任, 避免向心/切向加速度污染姿态
 */
int attitude_ekf_update_acc_adaptive(attitude_ekf_t *ekf,
    float ax, float ay, float az, float acc_noise_std)
{
    float q0 = ekf->q[0], q1 = ekf->q[1], q2 = ekf->q[2], q3 = ekf->q[3];

    float gx = 2.0f * (q1*q3 - q0*q2);
    float gy = 2.0f * (q2*q3 + q0*q1);
    float gz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

    float y[3] = {ax - gx, ay - gy, az - gz};

    float H[3][4] = {
        {-2.0f*q2,  2.0f*q3, -2.0f*q0,  2.0f*q1},
        { 2.0f*q1,  2.0f*q0,  2.0f*q3,  2.0f*q2},
        { 2.0f*q0, -2.0f*q1, -2.0f*q2,  2.0f*q3}
    };

    float HP[3][4];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 4; j++) {
            HP[i][j] = 0;
            for (int k = 0; k < 4; k++)
                HP[i][j] += H[i][k] * ekf->P[k][j];
        }

    float acc_var = acc_noise_std * acc_noise_std;
    float S[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            S[i][j] = (i == j) ? acc_var : 0.0f;
            for (int k = 0; k < 4; k++)
                S[i][j] += HP[i][k] * H[j][k];
        }

    float det = S[0][0] * (S[1][1]*S[2][2] - S[1][2]*S[2][1])
              - S[0][1] * (S[1][0]*S[2][2] - S[1][2]*S[2][0])
              + S[0][2] * (S[1][0]*S[2][1] - S[1][1]*S[2][0]);

    if (fabsf(det) < 1e-12f)
        return -1;

    float inv_det = 1.0f / det;
    float Sinv[3][3];
    Sinv[0][0] = (S[1][1]*S[2][2] - S[1][2]*S[2][1]) * inv_det;
    Sinv[0][1] = (S[0][2]*S[2][1] - S[0][1]*S[2][2]) * inv_det;
    Sinv[0][2] = (S[0][1]*S[1][2] - S[0][2]*S[1][1]) * inv_det;
    Sinv[1][0] = Sinv[0][1];
    Sinv[1][1] = (S[0][0]*S[2][2] - S[0][2]*S[2][0]) * inv_det;
    Sinv[1][2] = (S[0][2]*S[1][0] - S[0][0]*S[1][2]) * inv_det;
    Sinv[2][0] = Sinv[0][2];
    Sinv[2][1] = Sinv[1][2];
    Sinv[2][2] = (S[0][0]*S[1][1] - S[0][1]*S[1][0]) * inv_det;

    float PHT[4][3];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) {
            PHT[i][j] = 0;
            for (int k = 0; k < 4; k++)
                PHT[i][j] += ekf->P[i][k] * H[j][k];
        }

    float K[4][3];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0;
            for (int k = 0; k < 3; k++)
                K[i][j] += PHT[i][k] * Sinv[k][j];
        }

    for (int i = 0; i < 4; i++) {
        float dq = 0;
        for (int j = 0; j < 3; j++)
            dq += K[i][j] * y[j];
        ekf->q[i] += dq;
    }

    float norm = sqrtf(ekf->q[0]*ekf->q[0] + ekf->q[1]*ekf->q[1] +
                       ekf->q[2]*ekf->q[2] + ekf->q[3]*ekf->q[3]);
    if (norm > 1e-6f) {
        float inv = 1.0f / norm;
        for (int i = 0; i < 4; i++)
            ekf->q[i] *= inv;
    }

    float newP[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            newP[i][j] = ekf->P[i][j];
            for (int k = 0; k < 4; k++) {
                float kh_sum = 0;
                for (int l = 0; l < 3; l++)
                    kh_sum += K[i][l] * H[l][k];
                newP[i][j] -= kh_sum * ekf->P[k][j];
            }
        }

    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            ekf->P[i][j] = newP[i][j];

    for (int i = 0; i < 4; i++)
        for (int j = i + 1; j < 4; j++) {
            float avg = (ekf->P[i][j] + ekf->P[j][i]) * 0.5f;
            ekf->P[i][j] = avg;
            ekf->P[j][i] = avg;
        }

    return 0;
}

/*
 * 四元数 → ZYX 欧拉角
 *
 * ZYX 旋转顺序: R = Rz(yaw) · Ry(pitch) · Rx(roll)
 *
 * 使用 atan2f 代替 asinf 做俯仰角, 实现 -180°~+180° 全范围:
 *   asinf(>90°) → 截断 → 诡异跳变
 *   atan2f  → 通过 cos(pitch) 的符号判断象限 → 全范围
 *
 * cos(pitch) 符号判定:
 *   R[2][2] = q0² - q1² - q2² + q3²
 *   = cos(pitch)·cos(roll), 与 cos(pitch) 同号 (|roll| < 90° 时)
 *   故: cos(pitch) ≥ 0  ⇔  R[2][2] ≥ 0  (机身未倒置)
 *
 * 注意: 当 |pitch| > 90° 时, ZYX 表述中 roll/yaw 会翻转 180°,
 *       这是 ZYX 欧拉角固有的, 不是 bug
 */
void attitude_ekf_get_euler(const attitude_ekf_t *ekf, float *roll, float *pitch, float *yaw)
{
    float q0 = ekf->q[0], q1 = ekf->q[1], q2 = ekf->q[2], q3 = ekf->q[3];

    float sin_p = 2.0f * (q0*q2 - q1*q3);
    if (sin_p > 1.0f) sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;
    float cos_p_abs = sqrtf(1.0f - sin_p*sin_p);
    float cos_p_sign = (q0*q0 - q1*q1 - q2*q2 + q3*q3 >= 0.0f) ? 1.0f : -1.0f;
    *pitch = atan2f(sin_p, cos_p_sign * cos_p_abs);

    *roll  = atan2f(2.0f*(q2*q3 + q0*q1), q0*q0 - q1*q1 - q2*q2 + q3*q3);
    *yaw   = atan2f(2.0f*(q1*q2 + q0*q3), q0*q0 + q1*q1 - q2*q2 - q3*q3);
}
