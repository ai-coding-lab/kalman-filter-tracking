// Main application
(function() {
    'use strict';

    // Canvas elements
    const mainCanvas = document.getElementById('mainCanvas');
    const mainCtx = mainCanvas.getContext('2d');
    const errorCanvas = document.getElementById('errorCanvas');
    const errorCtx = errorCanvas.getContext('2d');

    // Controls
    const processNoiseSlider = document.getElementById('processNoise');
    const processNoiseValue = document.getElementById('processNoiseValue');
    const measurementNoiseSlider = document.getElementById('measurementNoise');
    const measurementNoiseValue = document.getElementById('measurementNoiseValue');
    const showCovarianceCheckbox = document.getElementById('showCovariance');
    const showTrailCheckbox = document.getElementById('showTrail');

    // Colors
    const COLORS = {
        measured: '#ff6b6b',
        predicted: '#4ecdc4',
        estimated: '#45b7d1',
        covariance: 'rgba(78, 205, 196, 0.3)',
        covariancePredicted: 'rgba(78, 205, 196, 0.15)',
        trail: {
            measured: 'rgba(255, 107, 107, 0.4)',
            estimated: 'rgba(69, 183, 209, 0.6)'
        },
        grid: 'rgba(255, 255, 255, 0.05)',
        errorLine: '#45b7d1'
    };

    // State
    const kalman = new KalmanFilter2D();
    let initialized = false;
    let mouseX = 0;
    let mouseY = 0;
    let lastUpdate = 0;

    // Trail history
    const MAX_TRAIL_LENGTH = 100;
    const measuredTrail = [];
    const estimatedTrail = [];

    // Error history for graph
    const MAX_ERROR_HISTORY = 200;
    const errorHistory = [];

    // Current positions
    let currentMeasured = { x: 0, y: 0 };
    let currentPredicted = { x: 0, y: 0 };
    let currentEstimated = { x: 0, y: 0 };

    // Resize handling
    function resizeCanvas() {
        const container = mainCanvas.parentElement;
        const rect = container.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;

        mainCanvas.width = rect.width * dpr;
        mainCanvas.height = rect.height * dpr;
        mainCanvas.style.width = rect.width + 'px';
        mainCanvas.style.height = rect.height + 'px';
        mainCtx.scale(dpr, dpr);

        const errorRect = errorCanvas.parentElement.getBoundingClientRect();
        errorCanvas.width = errorRect.width * dpr;
        errorCanvas.height = 80 * dpr;
        errorCanvas.style.width = errorRect.width + 'px';
        errorCanvas.style.height = '80px';
        errorCtx.scale(dpr, dpr);
    }

    // Add Gaussian noise
    function addNoise(value, stdDev) {
        // Box-Muller transform
        const u1 = Math.random();
        const u2 = Math.random();
        const z = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
        return value + z * stdDev;
    }

    // Draw grid
    function drawGrid() {
        const width = mainCanvas.clientWidth;
        const height = mainCanvas.clientHeight;
        const gridSize = 50;

        mainCtx.strokeStyle = COLORS.grid;
        mainCtx.lineWidth = 1;

        for (let x = 0; x < width; x += gridSize) {
            mainCtx.beginPath();
            mainCtx.moveTo(x, 0);
            mainCtx.lineTo(x, height);
            mainCtx.stroke();
        }

        for (let y = 0; y < height; y += gridSize) {
            mainCtx.beginPath();
            mainCtx.moveTo(0, y);
            mainCtx.lineTo(width, y);
            mainCtx.stroke();
        }
    }

    // Draw covariance ellipse
    function drawCovarianceEllipse(x, y, cov, color) {
        const params = kalman.computeEllipseParams(cov);

        mainCtx.save();
        mainCtx.translate(x, y);
        mainCtx.rotate(params.angle);

        mainCtx.beginPath();
        mainCtx.ellipse(0, 0, params.width / 2, params.height / 2, 0, 0, 2 * Math.PI);
        mainCtx.fillStyle = color;
        mainCtx.fill();
        mainCtx.strokeStyle = color.replace('0.3', '0.6').replace('0.15', '0.3');
        mainCtx.lineWidth = 1;
        mainCtx.stroke();

        mainCtx.restore();
    }

    // Draw trail
    function drawTrail(trail, color) {
        if (trail.length < 2) return;

        mainCtx.beginPath();
        mainCtx.moveTo(trail[0].x, trail[0].y);

        for (let i = 1; i < trail.length; i++) {
            mainCtx.lineTo(trail[i].x, trail[i].y);
        }

        mainCtx.strokeStyle = color;
        mainCtx.lineWidth = 2;
        mainCtx.lineCap = 'round';
        mainCtx.lineJoin = 'round';
        mainCtx.stroke();
    }

    // Draw point
    function drawPoint(x, y, color, radius = 8, label = '') {
        mainCtx.beginPath();
        mainCtx.arc(x, y, radius, 0, 2 * Math.PI);
        mainCtx.fillStyle = color;
        mainCtx.fill();

        // Outer ring
        mainCtx.beginPath();
        mainCtx.arc(x, y, radius + 3, 0, 2 * Math.PI);
        mainCtx.strokeStyle = color;
        mainCtx.lineWidth = 2;
        mainCtx.stroke();
    }

    // Draw velocity vector
    function drawVelocityVector(x, y, vx, vy, color) {
        const scale = 10;
        const endX = x + vx * scale;
        const endY = y + vy * scale;

        mainCtx.beginPath();
        mainCtx.moveTo(x, y);
        mainCtx.lineTo(endX, endY);
        mainCtx.strokeStyle = color;
        mainCtx.lineWidth = 2;
        mainCtx.stroke();

        // Arrow head
        const angle = Math.atan2(vy, vx);
        const headLength = 8;

        mainCtx.beginPath();
        mainCtx.moveTo(endX, endY);
        mainCtx.lineTo(
            endX - headLength * Math.cos(angle - Math.PI / 6),
            endY - headLength * Math.sin(angle - Math.PI / 6)
        );
        mainCtx.moveTo(endX, endY);
        mainCtx.lineTo(
            endX - headLength * Math.cos(angle + Math.PI / 6),
            endY - headLength * Math.sin(angle + Math.PI / 6)
        );
        mainCtx.stroke();
    }

    // Draw error graph
    function drawErrorGraph() {
        const width = errorCanvas.clientWidth;
        const height = 80;

        errorCtx.clearRect(0, 0, width, height);

        if (errorHistory.length < 2) return;

        // Find max error for scaling
        const maxError = Math.max(...errorHistory, 50);

        // Draw graph
        errorCtx.beginPath();
        const step = width / MAX_ERROR_HISTORY;

        for (let i = 0; i < errorHistory.length; i++) {
            const x = i * step;
            const y = height - (errorHistory[i] / maxError) * (height - 10);

            if (i === 0) {
                errorCtx.moveTo(x, y);
            } else {
                errorCtx.lineTo(x, y);
            }
        }

        errorCtx.strokeStyle = COLORS.errorLine;
        errorCtx.lineWidth = 2;
        errorCtx.stroke();

        // Fill area under curve
        errorCtx.lineTo((errorHistory.length - 1) * step, height);
        errorCtx.lineTo(0, height);
        errorCtx.closePath();
        errorCtx.fillStyle = 'rgba(69, 183, 209, 0.2)';
        errorCtx.fill();

        // Draw current error value
        if (errorHistory.length > 0) {
            const currentError = errorHistory[errorHistory.length - 1];
            errorCtx.fillStyle = COLORS.estimated;
            errorCtx.font = '12px monospace';
            errorCtx.fillText(`Error: ${currentError.toFixed(1)}px`, 10, 20);
        }
    }

    // Main render function
    function render() {
        const width = mainCanvas.clientWidth;
        const height = mainCanvas.clientHeight;

        mainCtx.clearRect(0, 0, width, height);

        // Draw grid
        drawGrid();

        if (!initialized) {
            // Draw instruction
            mainCtx.fillStyle = 'rgba(255, 255, 255, 0.5)';
            mainCtx.font = '16px sans-serif';
            mainCtx.textAlign = 'center';
            mainCtx.fillText('Move mouse to start tracking', width / 2, height / 2);
            return;
        }

        // Draw trails
        if (showTrailCheckbox.checked) {
            drawTrail(measuredTrail, COLORS.trail.measured);
            drawTrail(estimatedTrail, COLORS.trail.estimated);
        }

        // Draw covariance ellipses
        if (showCovarianceCheckbox.checked) {
            // Predicted covariance (lighter)
            const predCov = kalman.getPredictedPositionCovariance();
            drawCovarianceEllipse(
                currentPredicted.x,
                currentPredicted.y,
                predCov,
                COLORS.covariancePredicted
            );

            // Estimated covariance
            const estCov = kalman.getPositionCovariance();
            drawCovarianceEllipse(
                currentEstimated.x,
                currentEstimated.y,
                estCov,
                COLORS.covariance
            );
        }

        // Draw velocity vector from estimated position
        drawVelocityVector(
            currentEstimated.x,
            currentEstimated.y,
            kalman.x[2],
            kalman.x[3],
            COLORS.estimated
        );

        // Draw points
        drawPoint(currentMeasured.x, currentMeasured.y, COLORS.measured, 6);
        drawPoint(currentPredicted.x, currentPredicted.y, COLORS.predicted, 5);
        drawPoint(currentEstimated.x, currentEstimated.y, COLORS.estimated, 8);

        // Draw error graph
        drawErrorGraph();
    }

    // Update function
    function update() {
        if (!initialized) return;

        // Get measurement noise level
        const measurementNoiseLevel = Math.sqrt(kalman.measurementNoise);

        // Add noise to mouse position
        const noisyX = addNoise(mouseX, measurementNoiseLevel);
        const noisyY = addNoise(mouseY, measurementNoiseLevel);
        currentMeasured = { x: noisyX, y: noisyY };

        // Kalman filter predict step
        const predicted = kalman.predict();
        currentPredicted = { x: predicted.x, y: predicted.y };

        // Kalman filter update step
        const estimated = kalman.update(noisyX, noisyY);
        currentEstimated = { x: estimated.x, y: estimated.y };

        // Update trails
        measuredTrail.push({ x: noisyX, y: noisyY });
        estimatedTrail.push({ x: estimated.x, y: estimated.y });

        if (measuredTrail.length > MAX_TRAIL_LENGTH) {
            measuredTrail.shift();
        }
        if (estimatedTrail.length > MAX_TRAIL_LENGTH) {
            estimatedTrail.shift();
        }

        // Calculate and store error
        const error = Math.sqrt(
            Math.pow(estimated.x - mouseX, 2) +
            Math.pow(estimated.y - mouseY, 2)
        );
        errorHistory.push(error);
        if (errorHistory.length > MAX_ERROR_HISTORY) {
            errorHistory.shift();
        }
    }

    // Animation loop
    function animate(timestamp) {
        // Update at ~30fps for smoother noise visualization
        if (timestamp - lastUpdate > 33) {
            update();
            lastUpdate = timestamp;
        }

        render();
        requestAnimationFrame(animate);
    }

    // Mouse event handlers
    function handleMouseMove(e) {
        const rect = mainCanvas.getBoundingClientRect();
        mouseX = e.clientX - rect.left;
        mouseY = e.clientY - rect.top;

        if (!initialized) {
            initialized = true;
            kalman.initialize(mouseX, mouseY);
        }
    }

    function handleTouchMove(e) {
        e.preventDefault();
        const touch = e.touches[0];
        const rect = mainCanvas.getBoundingClientRect();
        mouseX = touch.clientX - rect.left;
        mouseY = touch.clientY - rect.top;

        if (!initialized) {
            initialized = true;
            kalman.initialize(mouseX, mouseY);
        }
    }

    // Control event handlers
    function handleProcessNoiseChange() {
        const value = parseFloat(processNoiseSlider.value);
        processNoiseValue.textContent = value.toFixed(1);
        kalman.setProcessNoise(value);
    }

    function handleMeasurementNoiseChange() {
        const value = parseFloat(measurementNoiseSlider.value);
        measurementNoiseValue.textContent = value;
        kalman.setMeasurementNoise(value);
    }

    // Initialize
    function init() {
        // Set up canvas
        resizeCanvas();
        window.addEventListener('resize', resizeCanvas);

        // Mouse/touch events
        mainCanvas.addEventListener('mousemove', handleMouseMove);
        mainCanvas.addEventListener('touchmove', handleTouchMove, { passive: false });

        // Control events
        processNoiseSlider.addEventListener('input', handleProcessNoiseChange);
        measurementNoiseSlider.addEventListener('input', handleMeasurementNoiseChange);

        // Start animation
        requestAnimationFrame(animate);
    }

    // Start when DOM is ready
    if (document.readyState === 'loading') {
        document.addEventListener('DOMContentLoaded', init);
    } else {
        init();
    }
})();
