/**
 * VISION BEYOND SIGHT — SISTEMA ASISTIVO DE MOVILIDAD Y TELEMETRÍA
 * Mapeo de Cobertura Espacial y Detección de Obstáculos orientado por MPU-6050.
 * Diseño Accesible, Tipografía de Alta Legibilidad y Composición Libre de Solapamientos.
 */

const state = {
  maxRangeCm: 150,
  currentYaw: 0.0,      // Rumbo de orientación del bastón (MPU-6050)
  targetYaw: 0.0,
  servoAngle: 90,       // Ángulo del sensor (45° Izquierda, 90° Frente, 135° Derecha)
  targetServo: 90,
  modo: 0,              // 0: Vigilancia Frontal Fija, 1: Mapeo Situacional, 2: Control de Suelo
  pitch: 0.0,
  roll: 0.0,
  inclination: 0.0,
  stability: 0.0,
  distFrontCm: -1,
  distSueloCm: 35.0,
  refSueloCm: 35.0,
  isFallAlarm: false,
  isRiskAlarm: false,
  isDropOff: false,
  isMuted: false,
  isConnected: false,
  isSimulation: false,
  packetCount: 0,
  obstacles: []         // Obstáculos detectados en el entorno
};

const dom = {
  radarCanvas: document.getElementById('radarCanvas'),
  attitudeCanvas: document.getElementById('attitudeCanvas'),
  lblYawVal: document.getElementById('lblYawVal'),
  lblServoVal: document.getElementById('lblServoVal'),
  lblDistVal: document.getElementById('lblDistVal'),
  valCaida: document.getElementById('valCaida'),
  cardCaida: document.getElementById('cardCaida'),
  valDesnivel: document.getElementById('valDesnivel'),
  cardDesnivel: document.getElementById('cardDesnivel'),
  valSuelo: document.getElementById('valSuelo'),
  valMute: document.getElementById('valMute'),
  valIncl: document.getElementById('valIncl'),
  valEst: document.getElementById('valEst'),
  valPitch: document.getElementById('valPitch'),
  valRoll: document.getElementById('valRoll'),
  connBadge: document.getElementById('connBadge'),
  connStatusText: document.getElementById('connStatusText'),
  portSelect: document.getElementById('portSelect'),
  baudSelect: document.getElementById('baudSelect'),
  btnConnect: document.getElementById('btnConnect'),
  btnSimToggle: document.getElementById('btnSimToggle'),
  terminalLog: document.getElementById('terminalLog'),
  lblPacketCount: document.getElementById('lblPacketCount'),
  simPanel: document.getElementById('simPanel'),
  simYawSlider: document.getElementById('simYawSlider'),
  simYawVal: document.getElementById('simYawVal'),
  simInclSlider: document.getElementById('simInclSlider'),
  simInclVal: document.getElementById('simInclVal'),
  simDistSlider: document.getElementById('simDistSlider'),
  simDistVal: document.getElementById('simDistVal'),
  rangePills: document.querySelectorAll('.range-btn'),
  
  // Elementos de Modo de Mapeo y Rumbo en DOM
  radarModeBadge: document.getElementById('radarModeBadge'),
  radarModeText: document.getElementById('radarModeText'),
  lblCompassHeading: document.getElementById('lblCompassHeading'),
  
  // Modal de Personalización de Logo
  btnOpenLogoModal: document.getElementById('btnOpenLogoModal'),
  btnCloseLogoModal: document.getElementById('btnCloseLogoModal'),
  logoModal: document.getElementById('logoModal'),
  currentLogoContent: document.getElementById('currentLogoContent'),
  presetOptions: document.querySelectorAll('.preset-logo-option'),
  logoFileInput: document.getElementById('logoFileInput'),
  btnResetDefaultLogo: document.getElementById('btnResetDefaultLogo'),
  btnApplyLogo: document.getElementById('btnApplyLogo')
};

const canvasCtx = dom.radarCanvas.getContext('2d');
const postureCtx = dom.attitudeCanvas.getContext('2d');
let ws = null;
let selectedLogoPreset = 'assistive';
let uploadedLogoData = null;

// ==========================================
// 1. MOTOR DE MAPEO DE COBERTURA ESPACIAL
// ==========================================

function drawSpatialCoverage() {
  const width = dom.radarCanvas.width;
  const height = dom.radarCanvas.height;
  const cx = width / 2;
  const cy = height / 2;
  // Margen amplio para evitar que cualquier etiqueta se corte en los bordes
  const radius = cx - 56;

  // Suavizado de interpolación angular
  state.currentYaw += (state.targetYaw - state.currentYaw) * 0.15;
  state.servoAngle += (state.targetServo - state.servoAngle) * 0.25;

  canvasCtx.clearRect(0, 0, width, height);

  // Fondo del cuadrante asistivo
  const bgGrad = canvasCtx.createRadialGradient(cx, cy, 10, cx, cy, radius);
  bgGrad.addColorStop(0, '#151d2c');
  bgGrad.addColorStop(0.7, '#0f1624');
  bgGrad.addColorStop(1, '#090d16');
  canvasCtx.fillStyle = bgGrad;
  canvasCtx.beginPath();
  canvasCtx.arc(cx, cy, radius, 0, Math.PI * 2);
  canvasCtx.fill();

  // -------------------------------------------------------------
  // Retícula Espacial que rota según el Giroscopio (MPU-6050)
  // -------------------------------------------------------------
  canvasCtx.save();
  canvasCtx.translate(cx, cy);
  const yawRad = (state.currentYaw * Math.PI) / 180;
  canvasCtx.rotate(-yawRad);

  // Anillos de distancia concéntricos
  const rings = 4;
  for (let i = 1; i <= rings; i++) {
    const r = (radius / rings) * i;
    canvasCtx.strokeStyle = (i === rings) ? 'rgba(251, 191, 36, 0.45)' : 'rgba(255, 255, 255, 0.09)';
    canvasCtx.lineWidth = (i === rings) ? 1.8 : 1;
    canvasCtx.beginPath();
    canvasCtx.arc(0, 0, r, 0, Math.PI * 2);
    canvasCtx.stroke();
  }

  // Ejes radiales de los tres sectores asistivos
  const sectorAngles = [-45, 0, 45];
  sectorAngles.forEach((sa) => {
    const sRad = ((-90 + sa) * Math.PI) / 180;
    canvasCtx.strokeStyle = 'rgba(251, 191, 36, 0.25)';
    canvasCtx.setLineDash([4, 4]);
    canvasCtx.beginPath();
    canvasCtx.moveTo(0, 0);
    canvasCtx.lineTo(Math.cos(sRad) * radius, Math.sin(sRad) * radius);
    canvasCtx.stroke();
    canvasCtx.setLineDash([]);
  });

  // Marcadores de orientación exterior (0° a 360°)
  // Las leyendas (Frente, Der, Atrás, Izq) y números se des-rotan para permanecer siempre DERECHAS
  for (let a = 0; a < 360; a += 15) {
    const rad = (a * Math.PI) / 180;
    const isMajor = a % 45 === 0;
    const isCardinal = a % 90 === 0;
    const tickLen = isCardinal ? 10 : (isMajor ? 6 : 4);
    
    // Marcas de división
    canvasCtx.strokeStyle = isMajor ? 'rgba(251, 191, 36, 0.7)' : 'rgba(255, 255, 255, 0.2)';
    canvasCtx.lineWidth = isMajor ? 1.8 : 1;
    canvasCtx.beginPath();
    canvasCtx.moveTo(Math.cos(rad) * radius, Math.sin(rad) * radius);
    canvasCtx.lineTo(Math.cos(rad) * (radius + tickLen), Math.sin(rad) * (radius + tickLen));
    canvasCtx.stroke();

    if (isMajor) {
      const labelDist = radius + 22;
      const lx = Math.cos(rad) * labelDist;
      const ly = Math.sin(rad) * labelDist;

      canvasCtx.save();
      canvasCtx.translate(lx, ly);
      // Des-rotar por +yawRad para que el texto NUNCA quede al revés o inclinado
      canvasCtx.rotate(yawRad);
      canvasCtx.textAlign = 'center';
      canvasCtx.textBaseline = 'middle';

      let textLabel = '';
      const isFront = (a === 270);
      if (a === 270) textLabel = 'Frente (0°)';
      else if (a === 0) textLabel = 'Der (90°)';
      else if (a === 90) textLabel = 'Atrás (180°)';
      else if (a === 180) textLabel = 'Izq (270°)';
      else textLabel = `${(a + 90) % 360}°`;

      canvasCtx.fillStyle = isFront ? '#fbbf24' : (isCardinal ? '#ffffff' : '#94a3b8');
      canvasCtx.font = isFront ? '700 11px "Lexend", sans-serif' : '600 10px "Atkinson Hyperlegible", sans-serif';
      canvasCtx.fillText(textLabel, 0, 0);
      canvasCtx.restore();
    }
  }

  // Etiquetas métricas de los anillos de distancia (en posición fija vertical legible)
  for (let i = 1; i <= rings; i++) {
    const r = (radius / rings) * i;
    const rangeVal = Math.round((state.maxRangeCm / rings) * i);
    
    canvasCtx.save();
    canvasCtx.translate(0, -r);
    canvasCtx.rotate(yawRad); // Mantener texto derecho
    
    canvasCtx.fillStyle = 'rgba(17, 22, 34, 0.85)';
    canvasCtx.fillRect(-22, -8, 44, 16);
    canvasCtx.strokeStyle = 'rgba(255, 255, 255, 0.15)';
    canvasCtx.lineWidth = 1;
    canvasCtx.strokeRect(-22, -8, 44, 16);

    canvasCtx.fillStyle = '#fbbf24';
    canvasCtx.font = '600 10px "JetBrains Mono", monospace';
    canvasCtx.textAlign = 'center';
    canvasCtx.textBaseline = 'middle';
    canvasCtx.fillText(`${rangeVal}cm`, 0, 0);
    canvasCtx.restore();
  }

  canvasCtx.restore();

  // -------------------------------------------------------------
  // Cono Acústico del Sensor Ultrasónico HC-SR04 (Ámbar Cálido)
  // -------------------------------------------------------------
  const servoOffset = state.servoAngle - 90;
  const currentBeamAngle = (-90 + servoOffset);
  const beamRad = (currentBeamAngle * Math.PI) / 180;
  const beamFovRad = (22 * Math.PI) / 180;

  const coneGrad = canvasCtx.createRadialGradient(cx, cy, 5, cx, cy, radius);
  coneGrad.addColorStop(0, 'rgba(251, 191, 36, 0.4)');
  coneGrad.addColorStop(0.65, 'rgba(251, 191, 36, 0.12)');
  coneGrad.addColorStop(1, 'rgba(251, 191, 36, 0.0)');
  canvasCtx.fillStyle = coneGrad;
  canvasCtx.beginPath();
  canvasCtx.moveTo(cx, cy);
  canvasCtx.arc(cx, cy, radius, beamRad - beamFovRad / 2, beamRad + beamFovRad / 2);
  canvasCtx.closePath();
  canvasCtx.fill();

  // Eje central de emisión acústica
  canvasCtx.strokeStyle = '#fbbf24';
  canvasCtx.lineWidth = 2.5;
  canvasCtx.beginPath();
  canvasCtx.moveTo(cx, cy);
  canvasCtx.lineTo(cx + Math.cos(beamRad) * radius, cy + Math.sin(beamRad) * radius);
  canvasCtx.stroke();

  // -------------------------------------------------------------
  // Renderizado de Obstáculos Detectados en el Espacio
  // -------------------------------------------------------------
  const now = Date.now();
  state.obstacles = state.obstacles.filter(o => now - o.time < 3500);

  state.obstacles.forEach(obs => {
    const age = now - obs.time;
    const lifeRatio = 1 - (age / 3500);
    const rDist = (obs.dist / state.maxRangeCm) * radius;

    if (rDist <= radius) {
      const obsAngleRad = ((-90 + obs.relAngle - (state.currentYaw - obs.yawAtDetect)) * Math.PI) / 180;
      const ox = cx + Math.cos(obsAngleRad) * rDist;
      const oy = cy + Math.sin(obsAngleRad) * rDist;

      let obsColor = '#16a34a'; // Seguro (> 100 cm)
      if (obs.dist < 45) obsColor = '#dc2626'; // Peligro inminente (< 45 cm)
      else if (obs.dist < 100) obsColor = '#ea580c'; // Advertencia (< 100 cm)

      // Halo de aproximación
      canvasCtx.strokeStyle = obsColor;
      canvasCtx.globalAlpha = lifeRatio * 0.5;
      canvasCtx.lineWidth = 2;
      canvasCtx.beginPath();
      canvasCtx.arc(ox, oy, 6 + (1 - lifeRatio) * 12, 0, Math.PI * 2);
      canvasCtx.stroke();

      // Punto sólido central
      canvasCtx.fillStyle = obsColor;
      canvasCtx.globalAlpha = lifeRatio;
      canvasCtx.beginPath();
      canvasCtx.arc(ox, oy, 5.5, 0, Math.PI * 2);
      canvasCtx.fill();
      canvasCtx.globalAlpha = 1.0;

      // Caja de texto con distancia en cm (siempre derecha y legible)
      const tagText = `${Math.round(obs.dist)} cm`;
      canvasCtx.font = '700 11px "JetBrains Mono", monospace';
      const textWidth = canvasCtx.measureText(tagText).width;

      canvasCtx.fillStyle = 'rgba(17, 22, 34, 0.9)';
      canvasCtx.fillRect(ox + 9, oy - 16, textWidth + 10, 20);
      canvasCtx.strokeStyle = obsColor;
      canvasCtx.lineWidth = 1.5;
      canvasCtx.strokeRect(ox + 9, oy - 16, textWidth + 10, 20);

      canvasCtx.fillStyle = '#ffffff';
      canvasCtx.textAlign = 'left';
      canvasCtx.textBaseline = 'middle';
      canvasCtx.fillText(tagText, ox + 14, oy - 6);
    }
  });

  // Marcador central del Bastón / Usuario
  canvasCtx.fillStyle = '#fbbf24';
  canvasCtx.beginPath();
  canvasCtx.arc(cx, cy, 6.5, 0, Math.PI * 2);
  canvasCtx.fill();
  canvasCtx.strokeStyle = 'rgba(255, 255, 255, 0.5)';
  canvasCtx.lineWidth = 2;
  canvasCtx.beginPath();
  canvasCtx.arc(cx, cy, 13, 0, Math.PI * 2);
  canvasCtx.stroke();

  requestAnimationFrame(drawSpatialCoverage);
}

// ==========================================
// 2. INCLINÓMETRO Y POSTURA DE MARCHA
// ==========================================

function drawPostureHUD() {
  const w = dom.attitudeCanvas.width;
  const h = dom.attitudeCanvas.height;
  const cx = w / 2;
  const cy = h / 2;
  const r = cx - 8;

  postureCtx.clearRect(0, 0, w, h);

  // Fondo
  postureCtx.fillStyle = '#0f1624';
  postureCtx.beginPath();
  postureCtx.arc(cx, cy, r, 0, Math.PI * 2);
  postureCtx.fill();
  postureCtx.strokeStyle = 'rgba(255, 255, 255, 0.15)';
  postureCtx.lineWidth = 1.5;
  postureCtx.stroke();

  // Ejes de referencia vertical y horizontal
  postureCtx.strokeStyle = 'rgba(255, 255, 255, 0.15)';
  postureCtx.setLineDash([3, 3]);
  postureCtx.beginPath();
  postureCtx.moveTo(cx, cy - r + 10);
  postureCtx.lineTo(cx, cy + r - 10);
  postureCtx.moveTo(cx - r + 10, cy);
  postureCtx.lineTo(cx + r - 10, cy);
  postureCtx.stroke();
  postureCtx.setLineDash([]);

  // Ángulo de inclinación del bastón
  const tiltRad = (state.inclination * Math.PI) / 180;
  const caneLen = r * 0.75;
  const caneX = cx + Math.sin(tiltRad) * caneLen;
  const caneY = cy - Math.cos(tiltRad) * caneLen;

  const isDanger = state.inclination > 55.0;
  postureCtx.strokeStyle = isDanger ? '#dc2626' : '#fbbf24';
  postureCtx.lineWidth = 4;
  postureCtx.beginPath();
  postureCtx.moveTo(cx, cy);
  postureCtx.lineTo(caneX, caneY);
  postureCtx.stroke();

  // Empuñadura
  postureCtx.fillStyle = isDanger ? '#dc2626' : '#16a34a';
  postureCtx.beginPath();
  postureCtx.arc(caneX, caneY, 5.5, 0, Math.PI * 2);
  postureCtx.fill();

  // Punto de apoyo en suelo
  postureCtx.fillStyle = '#ffffff';
  postureCtx.beginPath();
  postureCtx.arc(cx, cy, 4.5, 0, Math.PI * 2);
  postureCtx.fill();

  // Valor numérico de inclinación (siempre derecho)
  postureCtx.fillStyle = isDanger ? '#dc2626' : '#fbbf24';
  postureCtx.font = '700 13px "JetBrains Mono", monospace';
  postureCtx.textAlign = 'center';
  postureCtx.textBaseline = 'middle';
  postureCtx.fillText(`${state.inclination.toFixed(1)}°`, cx, cy + r - 14);
}

// ==========================================
// 3. TELEMETRÍA Y CONTROL
// ==========================================

function registerObstacle(dist, servoAngle) {
  if (dist <= 0 || dist > state.maxRangeCm + 30) return;

  const relAngle = servoAngle - 90;
  const now = Date.now();
  const exists = state.obstacles.some(o => 
    Math.abs(o.dist - dist) < 5 && 
    Math.abs(o.relAngle - relAngle) < 6 && 
    (now - o.time) < 250
  );

  if (!exists) {
    state.obstacles.push({
      dist: dist,
      relAngle: relAngle,
      yawAtDetect: state.currentYaw,
      time: now
    });
  }
}

function updateTelemetryUI(data) {
  state.packetCount++;
  dom.lblPacketCount.textContent = `${state.packetCount} tramas`;

  if (data.modo !== undefined) {
    state.modo = parseInt(data.modo);
  }

  // Actualización del Modo en el DOM Superior
  if (dom.radarModeBadge && dom.radarModeText) {
    if (state.modo === 1 || Math.abs(state.servoAngle - 90) > 10) {
      dom.radarModeBadge.className = 'mode-pill mode-mapeo';
      dom.radarModeText.textContent = 'MODO: EXPLORACIÓN ANGULAR (3 SECTORES)';
    } else if (state.modo === 2) {
      dom.radarModeBadge.className = 'mode-pill mode-suelo';
      dom.radarModeText.textContent = 'MODO: CONTROL DE SUELO / DESNIVEL';
    } else {
      dom.radarModeBadge.className = 'mode-pill mode-vigilancia';
      dom.radarModeText.textContent = 'MODO: VIGILANCIA FRONTAL FIJA';
    }
  }

  if (data.yaw !== undefined) {
    state.targetYaw = parseFloat(data.yaw);
    dom.lblYawVal.textContent = `${state.targetYaw.toFixed(1)}°`;
    dom.simYawVal.textContent = `${Math.round(state.targetYaw)}°`;
    if (dom.lblCompassHeading) {
      dom.lblCompassHeading.textContent = `${state.targetYaw.toFixed(1)}°`;
    }
  }

  if (data.servo_ang !== undefined) {
    state.targetServo = parseInt(data.servo_ang);
    let secName = "Frente";
    if (state.targetServo < 70) secName = "Izq";
    else if (state.targetServo > 105) secName = "Der";
    dom.lblServoVal.textContent = `${state.targetServo}° (${secName})`;
  }

  if (data.frente !== undefined || data.dist_cm !== undefined) {
    const d = data.dist_cm !== undefined ? data.dist_cm : data.frente;
    state.distFrontCm = d;
    dom.lblDistVal.textContent = d > 0 ? `${d.toFixed(1)} cm` : '-- cm';
    if (d > 0 && d <= state.maxRangeCm) {
      registerObstacle(d, state.targetServo);
    }
  }

  if (data.incl !== undefined) {
    state.inclination = parseFloat(data.incl);
    state.pitch = state.inclination;
    dom.valIncl.textContent = `${state.inclination.toFixed(1)}°`;
    dom.simInclVal.textContent = `${Math.round(state.inclination)}°`;
  }
  if (data.pitch !== undefined) {
    state.pitch = parseFloat(data.pitch);
    dom.valPitch.textContent = `${state.pitch.toFixed(1)}°`;
  }
  if (data.roll !== undefined) {
    state.roll = parseFloat(data.roll);
    dom.valRoll.textContent = `${state.roll.toFixed(1)}°`;
  }
  if (data.est !== undefined) {
    state.stability = parseFloat(data.est);
    dom.valEst.textContent = state.stability.toFixed(2);
  }

  if (data.suelo !== undefined) state.distSueloCm = parseFloat(data.suelo);
  if (data.ref !== undefined) state.refSueloCm = parseFloat(data.ref);
  dom.valSuelo.textContent = `${state.distSueloCm.toFixed(1)} / ${state.refSueloCm.toFixed(1)} cm`;

  // Alarma de Caída
  state.isFallAlarm = !!data.caida;
  if (state.isFallAlarm) {
    dom.cardCaida.className = 'status-card alert-fall';
    dom.valCaida.textContent = '¡Alerta de Caída!';
  } else {
    dom.cardCaida.className = 'status-card';
    dom.valCaida.textContent = 'Normal';
    dom.valCaida.style.color = '#4ade80';
  }

  // Desnivel de suelo
  state.isDropOff = !!data.desnivel;
  if (state.isDropOff) {
    dom.cardDesnivel.className = 'status-card alert-dropoff';
    dom.valDesnivel.textContent = '¡Desnivel Detectado!';
  } else {
    dom.cardDesnivel.className = 'status-card';
    dom.valDesnivel.textContent = 'Superficie Plana';
    dom.valDesnivel.style.color = '#4ade80';
  }

  // Buzzer
  state.isMuted = !!data.mute;
  dom.valMute.textContent = state.isMuted ? 'Silenciado' : 'Habilitado';
  dom.valMute.style.color = state.isMuted ? 'var(--text-muted)' : '#fbbf24';

  drawPostureHUD();
}

function logTerminal(msg, colorClass = '') {
  const line = document.createElement('div');
  line.className = `log-entry ${colorClass}`;
  line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
  dom.terminalLog.appendChild(line);
  dom.terminalLog.scrollTop = dom.terminalLog.scrollHeight;
  while (dom.terminalLog.children.length > 50) {
    dom.terminalLog.removeChild(dom.terminalLog.firstChild);
  }
}

// ==========================================
// 4. WEBSOCKET & COMUNICACIÓN
// ==========================================

function connectWebSocket() {
  const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  const wsUrl = `${protocol}//${window.location.host}/ws`;

  ws = new WebSocket(wsUrl);

  ws.onopen = () => {
    logTerminal('Servidor local conectado con éxito.', 'success');
  };

  ws.onmessage = (event) => {
    try {
      const msg = jsonParseSafe(event.data);
      if (!msg) return;

      if (msg.type === 'init') {
        setConnectionState(msg.data.connected, msg.data.simulation, msg.data.port);
        if (msg.data.telemetry) updateTelemetryUI(msg.data.telemetry);
      } else if (msg.type === 'telemetry' || msg.type === 'gyro' || msg.type === 'mapeo') {
        updateTelemetryUI(msg.data);
      } else if (msg.type === 'status') {
        setConnectionState(msg.data.connected, msg.data.simulation, msg.data.port);
      } else if (msg.type === 'raw') {
        logTerminal(msg.data.line || JSON.stringify(msg.data), 'primary');
      } else if (msg.type === 'debug') {
        logTerminal(`DBG: incl=${msg.data.incl}° est=${msg.data.est}`, 'warning');
      }
    } catch (e) {
      console.error(e);
    }
  };

  ws.onclose = () => {
    logTerminal('Conexión perdida. Reintentando...', 'danger');
    setConnectionState(false, false);
    setTimeout(connectWebSocket, 2000);
  };
}

function jsonParseSafe(str) {
  try { return JSON.parse(str); } catch (e) { return null; }
}

function setConnectionState(connected, simulation, port = null) {
  state.isConnected = connected;
  state.isSimulation = simulation;

  if (simulation) {
    dom.connBadge.className = 'status-badge demo';
    dom.connStatusText.textContent = 'MODO DEMOSTRACIÓN';
    dom.btnConnect.textContent = 'Detener Demo';
    dom.btnConnect.className = 'btn btn-danger';
    dom.btnSimToggle.classList.add('active');
  } else if (connected) {
    dom.connBadge.className = 'status-badge connected';
    dom.connStatusText.textContent = `CONECTADO (${port || 'SERIAL'})`;
    dom.btnConnect.textContent = 'Desconectar';
    dom.btnConnect.className = 'btn btn-danger';
    dom.btnSimToggle.classList.remove('active');
  } else {
    dom.connBadge.className = 'status-badge disconnected';
    dom.connStatusText.textContent = 'DESCONECTADO';
    dom.btnConnect.textContent = 'Conectar';
    dom.btnConnect.className = 'btn btn-primary';
    dom.btnSimToggle.classList.remove('active');
  }
}

// ==========================================
// 5. GESTIÓN DE LOGOTIPO PERSONALIZADO
// ==========================================

const LOGO_PRESETS = {
  assistive: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
    <path d="M12 2a4 4 0 1 0 0 8 4 4 0 0 0 0-8z"></path>
    <path d="M7 21v-4a5 5 0 0 1 10 0v4"></path>
    <path d="M18 15l3 6"></path>
    <path d="M6 15l-3 6"></path>
  </svg>`,
  sensor: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
    <circle cx="12" cy="12" r="10"></circle>
    <path d="M12 6a6 6 0 0 1 6 6"></path>
    <path d="M12 10a2 2 0 0 1 2 2"></path>
    <circle cx="12" cy="12" r="1"></circle>
  </svg>`,
  institution: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
    <path d="M3 21h18"></path>
    <path d="M3 7l9-4 9 4"></path>
    <path d="M4 10h16"></path>
    <path d="M6 10v7"></path>
    <path d="M10 10v7"></path>
    <path d="M14 10v7"></path>
    <path d="M18 10v7"></path>
  </svg>`
};

function initLogoManager() {
  const savedLogo = localStorage.getItem('vbs_custom_logo');
  if (savedLogo) {
    if (savedLogo.startsWith('data:image')) {
      dom.currentLogoContent.innerHTML = `<img src="${savedLogo}" alt="Logo del Proyecto">`;
    } else if (LOGO_PRESETS[savedLogo]) {
      dom.currentLogoContent.innerHTML = LOGO_PRESETS[savedLogo];
      selectedLogoPreset = savedLogo;
    }
  }

  dom.btnOpenLogoModal.onclick = () => dom.logoModal.classList.add('open');
  dom.btnCloseLogoModal.onclick = () => dom.logoModal.classList.remove('open');
  dom.logoModal.onclick = (e) => {
    if (e.target === dom.logoModal) dom.logoModal.classList.remove('open');
  };

  dom.presetOptions.forEach(opt => {
    opt.onclick = () => {
      dom.presetOptions.forEach(o => o.classList.remove('selected'));
      opt.classList.add('selected');
      selectedLogoPreset = opt.dataset.preset;
      uploadedLogoData = null;
      dom.logoFileInput.value = '';
    };
  });

  dom.logoFileInput.onchange = (e) => {
    const file = e.target.files[0];
    if (file) {
      const reader = new FileReader();
      reader.onload = (ev) => {
        uploadedLogoData = ev.target.result;
        dom.presetOptions.forEach(o => o.classList.remove('selected'));
      };
      reader.readAsDataURL(file);
    }
  };

  dom.btnApplyLogo.onclick = () => {
    if (uploadedLogoData) {
      dom.currentLogoContent.innerHTML = `<img src="${uploadedLogoData}" alt="Logo del Proyecto">`;
      localStorage.setItem('vbs_custom_logo', uploadedLogoData);
      logTerminal('Logotipo personalizado actualizado.', 'success');
    } else if (LOGO_PRESETS[selectedLogoPreset]) {
      dom.currentLogoContent.innerHTML = LOGO_PRESETS[selectedLogoPreset];
      localStorage.setItem('vbs_custom_logo', selectedLogoPreset);
      logTerminal(`Logotipo institucional '${selectedLogoPreset}' aplicado.`, 'success');
    }
    dom.logoModal.classList.remove('open');
  };

  dom.btnResetDefaultLogo.onclick = () => {
    localStorage.removeItem('vbs_custom_logo');
    selectedLogoPreset = 'assistive';
    uploadedLogoData = null;
    dom.currentLogoContent.innerHTML = LOGO_PRESETS.assistive;
    dom.presetOptions.forEach(o => o.classList.remove('selected'));
    document.querySelector('[data-preset="assistive"]').classList.add('selected');
    dom.logoFileInput.value = '';
    dom.logoModal.classList.remove('open');
    logTerminal('Logotipo restablecido al valor oficial.', 'primary');
  };
}

// ==========================================
// 6. SISTEMA DE NOTIFICACIONES TOAST INTEGRADAS
// ==========================================

function showToast(title, message, type = 'info', durationMs = 5500) {
  const container = document.getElementById('toastContainer');
  if (!container) return;

  const toast = document.createElement('div');
  toast.className = `toast-message toast-${type}`;

  let iconSvg = '';
  if (type === 'error') {
    iconSvg = `<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" class="toast-icon">
      <circle cx="12" cy="12" r="10"></circle>
      <line x1="12" y1="8" x2="12" y2="12"></line>
      <line x1="12" y1="16" x2="12.01" y2="16"></line>
    </svg>`;
  } else if (type === 'success') {
    iconSvg = `<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" class="toast-icon">
      <path d="M22 11.08V12a10 10 0 1 1-5.93-9.14"></path>
      <polyline points="22 4 12 14.01 9 11.01"></polyline>
    </svg>`;
  } else if (type === 'warning') {
    iconSvg = `<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" class="toast-icon">
      <path d="M10.29 3.86L1.82 18a2 2 0 0 0 1.71 3h16.94a2 2 0 0 0 1.71-3L13.71 3.86a2 2 0 0 0-3.42 0z"></path>
      <line x1="12" y1="9" x2="12" y2="13"></line>
      <line x1="12" y1="17" x2="12.01" y2="17"></line>
    </svg>`;
  } else {
    iconSvg = `<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" class="toast-icon">
      <circle cx="12" cy="12" r="10"></circle>
      <line x1="12" y1="16" x2="12" y2="12"></line>
      <line x1="12" y1="8" x2="12.01" y2="8"></line>
    </svg>`;
  }

  toast.innerHTML = `
    ${iconSvg}
    <div class="toast-content">
      <span class="toast-title">${title}</span>
      <span class="toast-body">${message}</span>
    </div>
    <button class="toast-close-btn" title="Cerrar notificación">
      <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
        <line x1="18" y1="6" x2="6" y2="18"></line>
        <line x1="6" y1="6" x2="18" y2="18"></line>
      </svg>
    </button>
  `;

  const closeBtn = toast.querySelector('.toast-close-btn');
  closeBtn.onclick = () => {
    toast.style.opacity = '0';
    toast.style.transform = 'translateY(10px)';
    setTimeout(() => toast.remove(), 250);
  };

  container.appendChild(toast);

  setTimeout(() => {
    if (toast.parentNode) {
      toast.style.opacity = '0';
      toast.style.transform = 'translateY(10px)';
      setTimeout(() => toast.remove(), 250);
    }
  }, durationMs);
}

// ==========================================
// 7. EVENT LISTENERS
// ==========================================

async function fetchPorts() {
  try {
    const res = await fetch('/api/ports');
    const data = await res.json();
    dom.portSelect.innerHTML = '';

    if (data.ports && data.ports.length > 0) {
      data.ports.forEach(p => {
        const opt = document.createElement('option');
        opt.value = p.port;
        opt.textContent = `${p.port} - ${p.description}`;
        dom.portSelect.appendChild(opt);
      });
    } else {
      const opt = document.createElement('option');
      opt.value = '';
      opt.textContent = 'No se detectaron puertos COM';
      dom.portSelect.appendChild(opt);
    }
  } catch (e) {
    console.error("Error obteniendo puertos:", e);
  }
}

async function sendCmd(cmd) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ action: 'command', command: cmd }));
    logTerminal(`Comando transmitido: [${cmd}]`, 'primary');
  }
}

document.getElementById('btnCalibrar').onclick = () => sendCmd('C');
document.getElementById('btnMute').onclick = () => sendCmd('M');
document.getElementById('btnBarrido').onclick = () => sendCmd('P');
document.getElementById('btnReset').onclick = () => sendCmd('R');

dom.rangePills.forEach(btn => {
  btn.onclick = () => {
    dom.rangePills.forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    state.maxRangeCm = parseInt(btn.dataset.range, 10);
    logTerminal(`Escala de visualización ajustada a ${state.maxRangeCm} cm.`);
  };
});

dom.btnConnect.onclick = async () => {
  if (state.isConnected || state.isSimulation) {
    await fetch('/api/disconnect', { method: 'POST' });
    showToast('Desconectado', 'Se ha cerrado la sesión de telemetría.', 'info');
  } else {
    const port = dom.portSelect.value;
    const baudrate = dom.baudSelect.value;
    if (!port) {
      showToast('Selección de Puerto Requerida', 'Por favor elija un puerto COM o use el Modo Demostración.', 'warning');
      return;
    }
    
    try {
      const res = await fetch('/api/connect', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ port, baudrate, simulation: false })
      });
      
      if (!res.ok) {
        const err = await res.json();
        let detailMsg = err.detail || 'No se pudo abrir el puerto serie.';
        
        // Diagnóstico descriptivo para el usuario
        if (detailMsg.includes('OSError') || detailMsg.includes('dispositivo que no existe')) {
          detailMsg = `El puerto ${port} está registrado en Windows pero el dispositivo no responde. Si es Bluetooth (HC-06), verifica que esté encendido y emparejado. Si es USB, verifica que el cable esté bien conectado y que el Monitor Serie de Arduino IDE esté cerrado.`;
        }
        
        showToast(`Fallo al Conectar (${port})`, detailMsg, 'error', 8000);
        logTerminal(`[ERROR DE PUERTO] ${port}: ${err.detail}`, 'danger');
      } else {
        showToast('Conexión Exitosa', `Comunicación establecida en ${port} @ ${baudrate} bps.`, 'success');
      }
    } catch (networkErr) {
      showToast('Error de Red Local', 'No se pudo contactar con el servidor local.', 'error');
    }
  }
};

dom.btnSimToggle.onclick = async () => {
  if (state.isSimulation) {
    await fetch('/api/disconnect', { method: 'POST' });
    showToast('Simulación Finalizada', 'Modo demostración detenido.', 'info');
  } else {
    await fetch('/api/connect', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ simulation: true })
    });
    showToast('Modo Demostración Activo', 'Simulando telemetría de bastón y orientación por giroscopio.', 'success');
  }
};

dom.simYawSlider.oninput = (e) => {
  const y = parseFloat(e.target.value);
  dom.simYawVal.textContent = `${Math.round(y)}°`;
  state.targetYaw = y;
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ action: 'set_yaw', yaw: y }));
  }
};

dom.simInclSlider.oninput = (e) => {
  const inc = parseFloat(e.target.value);
  dom.simInclVal.textContent = `${Math.round(inc)}°`;
  state.inclination = inc;
  state.pitch = inc;
  dom.valIncl.textContent = `${inc.toFixed(1)}°`;
  drawPostureHUD();
};

dom.simDistSlider.oninput = (e) => {
  const d = parseFloat(e.target.value);
  dom.simDistVal.textContent = `${Math.round(d)} cm`;
  state.distFrontCm = d;
  registerObstacle(d, state.targetServo);
};

window.onload = () => {
  initLogoManager();
  fetchPorts();
  connectWebSocket();
  drawSpatialCoverage();
  drawPostureHUD();
};
