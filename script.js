
const canvas = document.getElementById("trackingChart");
const ctx = canvas.getContext("2d");

const speedInput = document.getElementById("speed");
const noiseInput = document.getElementById("noise");
const stepsInput = document.getElementById("steps");

let timer = null;

speedInput.addEventListener("input", () => {
    document.getElementById("speedValue").textContent =
        speedInput.value;
});

noiseInput.addEventListener("input", () => {
    document.getElementById("noiseValue").textContent =
        noiseInput.value;
});

// Generate Gaussian random noise
function gaussianNoise() {
    const u = 1 - Math.random();
    const v = Math.random();

    return Math.sqrt(-2 * Math.log(u)) *
           Math.cos(2 * Math.PI * v);
}

// Kalman Filter class
class KalmanFilter {

    constructor(measurementNoise) {

        this.position = 0;
        this.velocity = 0;

        // Initial covariance matrix
        this.P = [
            [100, 0],
            [0, 100]
        ];

        this.Q = 0.01;
        this.R = measurementNoise ** 2;
    }

    update(measurement) {

        // STEP 1: Prediction
        this.position += this.velocity;

        const p00 = this.P[0][0];
        const p01 = this.P[0][1];
        const p10 = this.P[1][0];
        const p11 = this.P[1][1];

        const a = p00 + p01 + p10 + p11 + this.Q;
        const b = p01 + p11;
        const c = p10 + p11;
        const d = p11 + this.Q;

        // STEP 2: Calculate Kalman Gain
        const S = a + this.R;

        const K0 = a / S;
        const K1 = c / S;

        // STEP 3: Measurement correction
        const innovation = measurement - this.position;

        this.position += K0 * innovation;
        this.velocity += K1 * innovation;

        // STEP 4: Update covariance
        this.P = [
            [(1 - K0) * a, (1 - K0) * b],
            [c - K1 * a, d - K1 * b]
        ];

        return this.position;
    }
}

// Root Mean Square Error
function calculateRMSE(actual, predicted) {

    if (actual.length === 0) return 0;

    let sum = 0;

    for (let i = 0; i < actual.length; i++) {
        sum += (actual[i] - predicted[i]) ** 2;
    }

    return Math.sqrt(sum / actual.length);
}

// Update dashboard statistics
function updateStats(actual, measured, estimated) {

    const sensorRMSE = calculateRMSE(actual, measured);
    const kalmanRMSE = calculateRMSE(actual, estimated);

    const reduction = sensorRMSE > 0
        ? (1 - kalmanRMSE / sensorRMSE) * 100
        : 0;

    document.getElementById("sensorError").textContent =
        sensorRMSE.toFixed(2) + " m";

    document.getElementById("kalmanError").textContent =
        kalmanRMSE.toFixed(2) + " m";

    document.getElementById("accuracy").textContent =
        reduction.toFixed(2) + "%";
}

// Draw graph
function drawGraph(actual, measured, estimated, total, maxY, minY) {

    const w = canvas.width;
    const h = canvas.height;

    const left = 65;
    const right = 25;
    const top = 25;
    const bottom = 55;

    const graphWidth = w - left - right;
    const graphHeight = h - top - bottom;

    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = "#0f172a";
    ctx.fillRect(0, 0, w, h);

    const getX = i =>
        left + (i / Math.max(total - 1, 1)) * graphWidth;

    const getY = value =>
        top + graphHeight -
        ((value - minY) / (maxY - minY)) * graphHeight;

    // Horizontal grid lines
    ctx.font = "12px Arial";

    for (let i = 0; i <= 5; i++) {

        const value = minY + (maxY - minY) * i / 5;
        const y = getY(value);

        ctx.strokeStyle = "#334155";
        ctx.beginPath();
        ctx.moveTo(left, y);
        ctx.lineTo(w - right, y);
        ctx.stroke();

        ctx.fillStyle = "#94a3b8";
        ctx.textAlign = "right";
        ctx.fillText(value.toFixed(0), left - 10, y + 4);
    }

    // X-axis labels
    for (let i = 0; i <= 5; i++) {

        const step = Math.round((total - 1) * i / 5);

        ctx.fillStyle = "#94a3b8";
        ctx.textAlign = "center";

        ctx.fillText(
            step,
            getX(step),
            h - bottom + 20
        );
    }

    // Axis titles
    ctx.fillStyle = "#cbd5e1";
    ctx.textAlign = "center";
    ctx.fillText("Time (seconds)", w / 2, h - 10);

    ctx.save();
    ctx.translate(15, h / 2);
    ctx.rotate(-Math.PI / 2);
    ctx.fillText("Position (meters)", 0, 0);
    ctx.restore();

    function drawLine(data, color, width) {

        if (data.length === 0) return;

        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = width;

        data.forEach((value, i) => {

            if (i === 0) {
                ctx.moveTo(getX(i), getY(value));
            } else {
                ctx.lineTo(getX(i), getY(value));
            }

        });

        ctx.stroke();
    }

    ctx.save();

    ctx.beginPath();
    ctx.rect(left, top, graphWidth, graphHeight);
    ctx.clip();

    // Actual position
    drawLine(actual, "#4ade80", 2);

    // Noisy sensor measurements
    measured.forEach((value, i) => {

        ctx.beginPath();
        ctx.fillStyle = "#fb7185";
        ctx.arc(getX(i), getY(value), 3, 0, Math.PI * 2);
        ctx.fill();

    });

    // Estimated position
    drawLine(estimated, "#38bdf8", 3);

    ctx.restore();
}

// Start simulation
function startSimulation() {

    clearInterval(timer);

    const speed = Number(speedInput.value);
    const noise = Number(noiseInput.value);
    const total = Number(stepsInput.value);

    const filter = new KalmanFilter(noise);

    const actual = [];
    const measured = [];
    const estimated = [];

    // Generate simulated sensor data
    const sensorData = Array.from(
        { length: total },
        (_, i) => i * speed + gaussianNoise() * noise
    );

    const maxY = Math.max(
        (total - 1) * speed,
        ...sensorData
    ) + 10;

    const minY = Math.min(0, ...sensorData) - 10;

    let step = 0;

    document.getElementById("status").textContent =
        "Simulation running...";

    updateStats([], [], []);

    drawGraph([], [], [], total, maxY, minY);

    timer = setInterval(() => {

        const realPosition = step * speed;

        const measurement = sensorData[step];

        const estimate = filter.update(measurement);

        actual.push(realPosition);
        measured.push(measurement);
        estimated.push(estimate);

        drawGraph(
            actual,
            measured,
            estimated,
            total,
            maxY,
            minY
        );

        updateStats(actual, measured, estimated);

        step++;

        document.getElementById("status").textContent =
            `Processing step ${step} of ${total}`;

        if (step >= total) {

            clearInterval(timer);

            document.getElementById("status").textContent =
                "Simulation completed successfully.";

        }

    }, 70);
}

// Reset simulation
function resetSimulation() {

    clearInterval(timer);

    speedInput.value = 2;
    noiseInput.value = 5;
    stepsInput.value = 50;

    document.getElementById("speedValue").textContent = 2;
    document.getElementById("noiseValue").textContent = 5;

    document.getElementById("status").textContent =
        "Ready for simulation";

    updateStats([], [], []);

    drawGraph([], [], [], 50, 110, -10);
}

document.getElementById("startBtn")
    .addEventListener("click", startSimulation);

document.getElementById("resetBtn")
    .addEventListener("click", resetSimulation);

resetSimulation();
