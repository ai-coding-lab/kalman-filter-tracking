/**
 * 2D Kalman Filter for mouse tracking
 * State vector: [x, y, vx, vy] (position and velocity)
 * Measurement: [x, y] (position only)
 */
class KalmanFilter2D {
    constructor() {
        // Time step
        this.dt = 1;

        // State vector [x, y, vx, vy]
        this.x = [0, 0, 0, 0];

        // State transition matrix F
        // x' = x + vx*dt
        // y' = y + vy*dt
        // vx' = vx
        // vy' = vy
        this.F = [
            [1, 0, this.dt, 0],
            [0, 1, 0, this.dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ];

        // Measurement matrix H (we only observe position)
        this.H = [
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ];

        // State covariance matrix P (initial uncertainty)
        this.P = [
            [1000, 0, 0, 0],
            [0, 1000, 0, 0],
            [0, 0, 1000, 0],
            [0, 0, 0, 1000]
        ];

        // Process noise covariance Q
        this.processNoise = 1;
        this.Q = this.buildProcessNoise(this.processNoise);

        // Measurement noise covariance R
        this.measurementNoise = 20;
        this.R = [
            [this.measurementNoise, 0],
            [0, this.measurementNoise]
        ];

        // Store predicted state for visualization
        this.xPredicted = [0, 0, 0, 0];
        this.PPredicted = this.copyMatrix(this.P);
    }

    buildProcessNoise(q) {
        // Discrete white noise model
        const dt = this.dt;
        const dt2 = dt * dt;
        const dt3 = dt2 * dt;
        const dt4 = dt3 * dt;

        return [
            [dt4/4 * q, 0, dt3/2 * q, 0],
            [0, dt4/4 * q, 0, dt3/2 * q],
            [dt3/2 * q, 0, dt2 * q, 0],
            [0, dt3/2 * q, 0, dt2 * q]
        ];
    }

    setProcessNoise(q) {
        this.processNoise = q;
        this.Q = this.buildProcessNoise(q);
    }

    setMeasurementNoise(r) {
        this.measurementNoise = r;
        this.R = [
            [r, 0],
            [0, r]
        ];
    }

    // Initialize state with first measurement
    initialize(x, y) {
        this.x = [x, y, 0, 0];
        this.P = [
            [this.measurementNoise, 0, 0, 0],
            [0, this.measurementNoise, 0, 0],
            [0, 0, 100, 0],
            [0, 0, 0, 100]
        ];
    }

    // Predict step
    predict() {
        // x_pred = F * x
        this.xPredicted = this.matVecMul(this.F, this.x);

        // P_pred = F * P * F^T + Q
        const FP = this.matMul(this.F, this.P);
        const FT = this.transpose(this.F);
        const FPFT = this.matMul(FP, FT);
        this.PPredicted = this.matAdd(FPFT, this.Q);

        return {
            x: this.xPredicted[0],
            y: this.xPredicted[1],
            vx: this.xPredicted[2],
            vy: this.xPredicted[3]
        };
    }

    // Update step
    update(zx, zy) {
        const z = [zx, zy];

        // Use predicted values
        const x_pred = this.xPredicted;
        const P_pred = this.PPredicted;

        // Innovation y = z - H * x_pred
        const Hx = this.matVecMul(this.H, x_pred);
        const y = [z[0] - Hx[0], z[1] - Hx[1]];

        // Innovation covariance S = H * P_pred * H^T + R
        const HP = this.matMul(this.H, P_pred);
        const HT = this.transpose(this.H);
        const HPHT = this.matMul(HP, HT);
        const S = this.matAdd(HPHT, this.R);

        // Kalman gain K = P_pred * H^T * S^-1
        const PHT = this.matMul(P_pred, HT);
        const Sinv = this.inverse2x2(S);
        const K = this.matMul(PHT, Sinv);

        // Updated state x = x_pred + K * y
        const Ky = this.matVecMul(K, y);
        this.x = x_pred.map((v, i) => v + Ky[i]);

        // Updated covariance P = (I - K * H) * P_pred
        const KH = this.matMul(K, this.H);
        const I = [
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ];
        const IKH = this.matSub(I, KH);
        this.P = this.matMul(IKH, P_pred);

        return {
            x: this.x[0],
            y: this.x[1],
            vx: this.x[2],
            vy: this.x[3]
        };
    }

    // Get position covariance for ellipse drawing
    getPositionCovariance() {
        return [
            [this.P[0][0], this.P[0][1]],
            [this.P[1][0], this.P[1][1]]
        ];
    }

    getPredictedPositionCovariance() {
        return [
            [this.PPredicted[0][0], this.PPredicted[0][1]],
            [this.PPredicted[1][0], this.PPredicted[1][1]]
        ];
    }

    // Matrix operations
    matMul(A, B) {
        const rowsA = A.length;
        const colsA = A[0].length;
        const colsB = B[0].length;
        const result = [];

        for (let i = 0; i < rowsA; i++) {
            result[i] = [];
            for (let j = 0; j < colsB; j++) {
                let sum = 0;
                for (let k = 0; k < colsA; k++) {
                    sum += A[i][k] * B[k][j];
                }
                result[i][j] = sum;
            }
        }
        return result;
    }

    matVecMul(A, v) {
        const result = [];
        for (let i = 0; i < A.length; i++) {
            let sum = 0;
            for (let j = 0; j < v.length; j++) {
                sum += A[i][j] * v[j];
            }
            result[i] = sum;
        }
        return result;
    }

    transpose(A) {
        const rows = A.length;
        const cols = A[0].length;
        const result = [];
        for (let j = 0; j < cols; j++) {
            result[j] = [];
            for (let i = 0; i < rows; i++) {
                result[j][i] = A[i][j];
            }
        }
        return result;
    }

    matAdd(A, B) {
        const result = [];
        for (let i = 0; i < A.length; i++) {
            result[i] = [];
            for (let j = 0; j < A[0].length; j++) {
                result[i][j] = A[i][j] + B[i][j];
            }
        }
        return result;
    }

    matSub(A, B) {
        const result = [];
        for (let i = 0; i < A.length; i++) {
            result[i] = [];
            for (let j = 0; j < A[0].length; j++) {
                result[i][j] = A[i][j] - B[i][j];
            }
        }
        return result;
    }

    inverse2x2(M) {
        const det = M[0][0] * M[1][1] - M[0][1] * M[1][0];
        if (Math.abs(det) < 1e-10) {
            return [[1, 0], [0, 1]];
        }
        return [
            [M[1][1] / det, -M[0][1] / det],
            [-M[1][0] / det, M[0][0] / det]
        ];
    }

    copyMatrix(M) {
        return M.map(row => [...row]);
    }

    // Compute eigenvalues and eigenvectors for 2x2 covariance matrix
    // Used for drawing covariance ellipse
    computeEllipseParams(cov) {
        const a = cov[0][0];
        const b = cov[0][1];
        const c = cov[1][0];
        const d = cov[1][1];

        // Eigenvalues
        const trace = a + d;
        const det = a * d - b * c;
        const discriminant = Math.sqrt(Math.max(0, trace * trace / 4 - det));

        const lambda1 = trace / 2 + discriminant;
        const lambda2 = trace / 2 - discriminant;

        // Semi-axes (95% confidence = chi-squared value 5.991 for 2 DOF)
        const chi2 = 5.991;
        const width = 2 * Math.sqrt(Math.max(0, chi2 * lambda1));
        const height = 2 * Math.sqrt(Math.max(0, chi2 * lambda2));

        // Rotation angle
        let angle = 0;
        if (Math.abs(b) > 1e-10 || Math.abs(a - d) > 1e-10) {
            angle = Math.atan2(2 * b, a - d) / 2;
        }

        return { width, height, angle };
    }
}
