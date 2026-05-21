const canvas = document.getElementById('radarCanvas');
const ctx = canvas.getContext('2d');
const connectBtn = document.getElementById('connectBtn');
const angleVal = document.getElementById('angleValue');
const distVal = document.getElementById('distValue');
const statusVal = document.getElementById('statusValue');

const centerX = canvas.width / 2;
const centerY = canvas.height;
const radius = canvas.width / 2;

let currentAngle = 0;
let points = [];
const maxDistance = 400; // Increased range to 4 metres for better wall detection

let port;
let reader;
let readLoopActive = false;

// Draw static radar elements
function drawRadarGrid() {
    ctx.strokeStyle = 'rgba(0, 255, 200, 0.3)';
    ctx.lineWidth = 1;
    
    for(let i = 1; i <= 4; i++) {
        ctx.beginPath();
        ctx.arc(centerX, centerY, (radius / 4) * i, Math.PI, 0);
        ctx.stroke();
    }

    for(let angle = 0; angle <= 180; angle += 30) {
        ctx.beginPath();
        ctx.moveTo(centerX, centerY);
        const rad = angle * Math.PI / 180;
        ctx.lineTo(centerX - radius * Math.cos(rad), centerY - radius * Math.sin(rad));
        ctx.stroke();
    }
}

// Draw sweeping line
function drawSweep(angle) {
    ctx.beginPath();
    ctx.moveTo(centerX, centerY);
    const rad = angle * Math.PI / 180;
    ctx.lineTo(centerX - radius * Math.cos(rad), centerY - radius * Math.sin(rad));
    
    ctx.shadowBlur = 10;
    ctx.shadowColor = '#00ffc8';
    ctx.strokeStyle = 'rgba(0, 255, 200, 0.8)';
    ctx.lineWidth = 3;
    ctx.stroke();
    
    // Sweep gradient fade
    ctx.beginPath();
    ctx.moveTo(centerX, centerY);
    // Draw trailing arc based on direction
    ctx.arc(centerX, centerY, radius, Math.PI - rad, Math.PI - (rad + 0.3), true);
    ctx.closePath();
    ctx.fillStyle = 'rgba(0, 255, 200, 0.1)';
    ctx.fill();
    
    ctx.shadowBlur = 0;
}

// Draw detected objects
function drawPoints() {
    const timeNow = Date.now();
    points = points.filter(p => timeNow - p.time < 3000);

    points.forEach(p => {
        const rad = p.angle * Math.PI / 180;
        let r = (p.distance / maxDistance) * radius;
        if(r > radius) r = radius;

        const px = centerX - r * Math.cos(rad);
        const py = centerY - r * Math.sin(rad);

        const age = timeNow - p.time;
        const opacity = 1 - (age / 3000);

        ctx.beginPath();
        ctx.arc(px, py, 4, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(255, 51, 102, ${opacity})`;
        ctx.shadowBlur = 15;
        ctx.shadowColor = '#ff3366';
        ctx.fill();
        ctx.shadowBlur = 0;
    });
}

function updateRadar() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    
    drawRadarGrid();
    drawPoints();
    drawSweep(currentAngle);
    
    requestAnimationFrame(updateRadar);
}

updateRadar();

async function connectSerial() {
    try {
        port = await navigator.serial.requestPort();
        await port.open({ baudRate: 115200 });
        
        statusVal.textContent = "Connected";
        statusVal.style.color = "#00ffc8";
        connectBtn.textContent = "Disconnect";
        connectBtn.style.background = "linear-gradient(45deg, #ff3366, #ff0044)";
        
        readLoopActive = true;
        readLoop();
    } catch (e) {
        console.error("Serial Connection Failed:", e);
    }
}

async function readLoop() {
    const decoder = new TextDecoderStream();
    const inputDone = port.readable.pipeTo(decoder.writable);
    const inputStream = decoder.readable;
    reader = inputStream.getReader();

    let buffer = "";

    try {
        while (readLoopActive) {
            const { value, done } = await reader.read();
            if (done) break;
            
            buffer += value;
            const lines = buffer.split('.');
            buffer = lines.pop();

            for (let line of lines) {
                line = line.trim();
                if(line) {
                    const parts = line.split(',');
                    if(parts.length === 2) {
                        const angle = parseInt(parts[0]);
                        const distance = parseInt(parts[1]);
                        
                        if(!isNaN(angle) && !isNaN(distance)) {
                            currentAngle = angle;
                            angleVal.textContent = angle + '°';
                            
                            // Valid object detected (filter out 0=clear path, 901/902=sensor errors)
                            const isValidReading = distance > 2 && distance < 900;
                            
                            if(isValidReading) {
                                distVal.textContent = distance + ' cm';
                                // Plot red dot on radar if within display range
                                points.push({
                                    angle: angle,
                                    distance: Math.min(distance, maxDistance),
                                    time: Date.now()
                                });
                            } else {
                                distVal.textContent = distance === 0 ? 'Clear' : '-- cm';
                            }
                        }
                    }
                }
            }
        }
    } catch (e) {
        console.error("Read Error:", e);
    } finally {
        reader.releaseLock();
    }
}

async function disconnectSerial() {
    readLoopActive = false;
    if(reader) {
        await reader.cancel();
    }
    if(port) {
        await port.close();
    }
    
    statusVal.textContent = "Disconnected";
    statusVal.style.color = "#ff3366";
    connectBtn.textContent = "Connect to Serial";
    connectBtn.style.background = "linear-gradient(45deg, #00ffc8, #00b4ff)";
}

connectBtn.addEventListener('click', () => {
    if(statusVal.textContent === "Disconnected") {
        connectSerial();
    } else {
        disconnectSerial();
    }
});
