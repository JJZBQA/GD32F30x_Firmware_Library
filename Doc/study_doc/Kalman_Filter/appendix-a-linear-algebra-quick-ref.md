# Appendix A — Linear Algebra Quick Reference

> **Purpose:** Essential matrix operations, covariance properties, and Jacobian patterns used in Kalman Filter and Extended Kalman Filter implementations.

---

## A.1 Matrix Operations — The Essentials

### Matrix Multiplication

```
For A (m×n) and B (n×p):
    C = A × B   (result is m×p)
    
    C[i][j] = Σ(k=0 to n-1) A[i][k] * B[k][j]

Rule: (m×n) × (n×p) = (m×p)
```

**2×2 Example (our most common case):**

```
    [a11 a12]   [b11 b12]   [a11*b11 + a12*b21,  a11*b12 + a12*b22]
    [        ] × [        ] = [                                   ]
    [a21 a22]   [b21 b22]   [a21*b11 + a22*b21,  a21*b12 + a22*b22]
```

**C Implementation (2×2):**
```c
void mat22_mult(const float A[4], const float B[4], float C[4]) {
    C[0] = A[0]*B[0] + A[1]*B[2];  /* C00 */
    C[1] = A[0]*B[1] + A[1]*B[3];  /* C01 */
    C[2] = A[2]*B[0] + A[3]*B[2];  /* C10 */
    C[3] = A[2]*B[1] + A[3]*B[3];  /* C11 */
}
```

```mermaid
flowchart LR
    subgraph "Visual: Rows × Columns"
        R1["Row 1 of A"] --> DOT1["Dot with Col 1 of B → C11"]
        R1 --> DOT2["Dot with Col 2 of B → C12"]
        R2["Row 2 of A"] --> DOT3["Dot with Col 1 of B → C21"]
        R2 --> DOT4["Dot with Col 2 of B → C22"]
    end
```

### Matrix Transpose

```
A^T[i][j] = A[j][i]

Rows become columns, columns become rows.
```

**2×2 Example:**
```
    [a  b]        [a  c]
    [      ]^T  = [      ]
    [c  d]        [b  d]
```

**C Implementation (2×2):**
```c
void mat22_transpose(const float A[4], float AT[4]) {
    AT[0] = A[0];  /* a */
    AT[1] = A[2];  /* c */
    AT[2] = A[1];  /* b */
    AT[3] = A[3];  /* d */
}
```

### Matrix-Vector Multiplication

```
y = A × x

[y1]   [a11 a12]   [x1]   [a11*x1 + a12*x2]
[  ] = [        ] × [  ] = [                ]
[y2]   [a21 a22]   [x2]   [a21*x1 + a22*x2]
```

**C Implementation:**
```c
void mat22_vec_mult(const float A[4], const float x[2], float y[2]) {
    y[0] = A[0]*x[0] + A[1]*x[1];
    y[1] = A[2]*x[0] + A[3]*x[1];
}
```

### Matrix Inverse (2×2)

```
        [ a  b ]
A =     [     ]
        [ c  d ]

Determinant: det = a*d - b*c

      1     [  d  -b ]
A^-1 = --- × [       ]
      det   [ -c   a ]

Only exists if det ≠ 0.
```

**C Implementation:**
```c
int mat22_inv(const float A[4], float Ainv[4]) {
    float det = A[0]*A[3] - A[1]*A[2];
    if (fabsf(det) < 1e-10f) return -1;  /* Singular matrix */
    
    float inv_det = 1.0f / det;
    Ainv[0] =  A[3] * inv_det;
    Ainv[1] = -A[1] * inv_det;
    Ainv[2] = -A[2] * inv_det;
    Ainv[3] =  A[0] * inv_det;
    return 0;
}
```

**Kalman Filter Note:** In our 2D KF with H=[1,0], we never need full matrix inversion:

```
S = H*P*H^T + R = P_hh + R  (scalar!)
K = P*H^T / S = [P_hh, P_vh]^T / S  (element-wise division)
```

---

## A.2 Covariance Matrix Properties

### What is a Covariance Matrix?

```
P = [ σ_x^2    cov(x,y) ]
    [               T   ]
    [ cov(y,x)   σ_y^2  ]

Properties:
1. Symmetric: P = P^T  →  cov(x,y) = cov(y,x)
2. Diagonal elements are variances (always ≥ 0)
3. Off-diagonal elements are covariances (can be +, -, or 0)
4. Positive semi-definite: x^T*P*x ≥ 0 for all x
```

### Covariance Ellipse Visualization

```mermaid
flowchart TD
    subgraph "P represents uncertainty as an ellipse"
        E1["Major axis: direction of highest uncertainty"]
        E2["Minor axis: direction of lowest uncertainty"]
        E3["Diagonal P: ellipse is tilted (correlation)"]
        E4["Diagonal P with zeros off-diagonal: ellipse aligned with axes"]
    end

    subgraph "Examples"
        P1["P = [4  0; 0  1] → Horizontal ellipse (4×1 aspect)"]
        P2["P = [1  0; 0  4] → Vertical ellipse (1×4 aspect)"]
        P3["P = [4  2; 2  4] → Tilted ellipse (correlation)"]
    end
```

### Covariance Propagation

**Linear Transformation:**
```
If:  y = A*x
Then: P_y = A * P_x * A^T

Interpretation: Uncertainty transforms with the same rule as the state.
```

**Example - Prediction Step:**
```
x_pred = A * x
P_pred = A * P * A^T + Q

The A*P*A^T term stretches/shrinks uncertainty according to dynamics.
Adding Q increases uncertainty (model isn't perfect).
```

### Covariance Update (Measurement)

```
P_new = (I - K*H) * P_old

The update SHRINKS uncertainty in directions where we got information.
The amount of shrinkage depends on Kalman gain K.
```

```mermaid
flowchart LR
    subgraph "Before measurement"
        B["Large uncertainty ellipse"]
    end

    subgraph "After measurement"
        A["Smaller ellipse, squeezed in measurement direction"]
    end

    B -->|Apply (I-KH)| A
```

---

## A.3 Jacobian Matrix — Linearization of Nonlinear Functions

### Definition

```
For vector function f(x) where x is n-dimensional:

    f(x) = [f1(x), f2(x), ..., fm(x)]^T

The Jacobian is an m×n matrix of partial derivatives:

    J[i][j] = ∂fi/∂xj

Each entry: "How much does output i change when input j changes slightly?"
```

### Computing Jacobians — Step by Step

**Example 1: Simple Nonlinear Function**

```
f(x) = [x1^2,  x1*x2,  sin(x2)]^T

Jacobian J = ∂f/∂x:

    [ ∂f1/∂x1   ∂f1/∂x2 ]   [ 2*x1      0      ]
    [ ∂f2/∂x1   ∂f2/∂x2 ] = [ x2        x1     ]
    [ ∂f3/∂x1   ∂f3/∂x2 ]   [ 0         cos(x2)]
```

**Example 2: Rotation (Our Attitude System)**

```
a_world = R(θ) * a_body, where R(θ) = [cosθ  -sinθ; sinθ  cosθ]

Treat as function of θ:
    f(θ) = R(θ) * a_body

Jacobian: df/dθ = dR/dθ * a_body

    dR/dθ = [-sinθ  -cosθ; cosθ  -sinθ]

    df/dθ = [-sinθ*ax - cosθ*ay,  cosθ*ax - sinθ*ay]^T
           = [-ay,  ax]^T  (when θ=0, cos=1, sin=0)
```

**Example 3: atan2 Measurement (Accelerometer Angles)**

```
roll = atan2(ay, az)

Treat as function of [ax, ay, az]:
    h(ay, az) = atan2(ay, az)

Jacobian (row vector):
    ∂h/∂ax = 0
    ∂h/∂ay = az / (ay^2 + az^2)
    ∂h/∂az = -ay / (ay^2 + az^2)

So: H = [0,  az/(ay^2+az^2),  -ay/(ay^2+az^2)]
```

```mermaid
flowchart TD
    subgraph "Jacobian = Best Linear Approximation"
        N["Nonlinear function f(x)"] --> T["Tangent at x̂: f(x) ≈ f(x̂) + J*(x-x̂)"]
        T --> J["J = Jacobian at x̂"]
    end
```

### Jacobian Rules of Thumb

```
1. For addition:    ∂(f+g)/∂x = ∂f/∂x + ∂g/∂x
2. For product:     ∂(f*g)/∂x = f*∂g/∂x + g*∂f/∂x  (product rule)
3. For chain:       ∂f(g(x))/∂x = ∂f/∂g * ∂g/∂x    (chain rule)
4. For atan2(y,x):  ∂/∂x = -y/(x^2+y^2),  ∂/∂y = x/(x^2+y^2)
5. For sin(x):      ∂/∂x = cos(x)
6. For cos(x):      ∂/∂x = -sin(x)
```

### Numerical Jacobian (When Analytical is Hard)

```c
/* Finite difference approximation */
float eps = 1e-6f;
for (int j = 0; j < n; j++) {
    float x_plus[2], x_minus[2];
    memcpy(x_plus, x, sizeof(x));
    memcpy(x_minus, x, sizeof(x));
    
    x_plus[j]  += eps;
    x_minus[j] -= eps;
    
    float f_plus[2], f_minus[2];
    f(x_plus, f_plus);   /* Evaluate function */
    f(x_minus, f_minus);
    
    for (int i = 0; i < m; i++) {
        J[i*n + j] = (f_plus[i] - f_minus[i]) / (2.0f * eps);
    }
}
```

**Pros:** Easy, works for any function.  
**Cons:** Slower, approximation error, needs function evaluation.

---

## A.4 Common KalFilter Matrix Patterns

### State Transition (A or F)

```
Constant position:
    A = [1]

Constant velocity (1D):
    A = [1  dt]
        [0   1 ]

Constant velocity (2D):
    A = [1 0 dt 0 ]
        [0 1 0  dt]
        [0 0 1  0 ]
        [0 0 0  1 ]

Constant acceleration (1D):
    A = [1  dt  0.5*dt^2]
        [0  1    dt     ]
        [0  0     1     ]
```

### Measurement (H)

```
Measuring position only:
    H = [1  0]  (for [pos, vel] state)

Measuring velocity only:
    H = [0  1]

Measuring both:
    H = [1  0]
        [0  1]
```

### Process Noise (Q)

```
Discrete white noise (position tracking):
    Q = q * [dt^4/4  dt^3/2]
            [dt^3/2   dt^2  ]

Where q is noise intensity parameter.
```

### Kalman Gain (K)

```
K = P*H^T * (H*P*H^T + R)^-1

Properties:
1. 0 ≤ K ≤ 1 (element-wise, for scalar case)
2. If R → 0 (perfect measurements): K → 1 (trust measurement)
3. If R → ∞ (noisy measurements): K → 0 (trust prediction)
4. If P → 0 (certain estimate): K → 0 (no correction needed)
```

---

## A.5 Useful Linear Algebra Identities

```
1. (A*B)^T = B^T * A^T
2. (A*B)^-1 = B^-1 * A^-1  (if inverses exist)
3. (A^T)^-1 = (A^-1)^T
4. I*A = A*I = A
5. A*0 = 0*A = 0
```

### Woodbury Matrix Identity (For Efficient Updates)

```
(A + U*C*V)^-1 = A^-1 - A^-1*U*(C^-1 + V*A^-1*U)^-1*V*A^-1

Useful for rank-k updates to matrix inverses.
In Kalman Filter: used for efficient multi-measurement updates.
```

### Joseph Form (Numerically Stable Covariance Update)

```
Standard:  P = (I - K*H) * P
Joseph:    P = (I - K*H) * P * (I - K*H)^T + K*R*K^T

The Joseph form guarantees symmetry and positive definiteness
even with numerical roundoff errors.
```

---

## A.6 Quick Reference Card

| Operation | Formula | C Code (2×2) |
|-----------|---------|--------------|
| **Mat Mult** | C = A×B | `C0=A0*B0+A1*B2; C1=A0*B1+A1*B3; C2=A2*B0+A3*B2; C3=A2*B1+A3*B3;` |
| **Transpose** | B = A^T | `B0=A0; B1=A2; B2=A1; B3=A3;` |
| **Vec Mult** | y = A×x | `y0=A0*x0+A1*x1; y1=A2*x0+A3*x1;` |
| **Inverse** | A^-1 | See function above |
| **Det** | det(A) | `A0*A3 - A1*A2` |
| **Trace** | tr(A) | `A0 + A3` |

---

**Next:** Appendix B — BMI323 & BMP280 Sensor Reference

**[Next: Appendix B →](appendix-b-bmi323-bmp280-reference.md)**