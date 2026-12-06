/**
 * AGV MECANUM PRODUCTION MOBILE TELEOP APPLICATION CORE
 * API Specification Compliance: docs/superpowers/plans/2026-11-03-mobile-api-contract.md
 * iPhone 15 Plus Landscape UX Architecture: docs/mockups/iphone15plus-teleop.html
 */

(function () {
  'use strict';

  // =========================================================================
  // APPLICATION CONFIGURATION & STATE
  // =========================================================================
  const CONFIG = {
    STATUS_POLL_INTERVAL_MS: 250,
    HEARTBEAT_INTERVAL_MS: 300,
    CMD_SEND_INTERVAL_MS: 50,
    CONTROL_REPLY_TIMEOUT_MS: 500, // Return path budget, not robot motion lifetime.
    YAW_MAX_RAD_S: 0.45,
    MAP_REFRESH_INTERVAL_MS: 2000,
    DEFAULT_FETCH_TIMEOUT_MS: 5000,
    // HTTP acknowledgement timeout is independent of the unchanged 250ms
    // backend motion watchdog. Delayed neutral acknowledgements are safe.
    CMD_FETCH_TIMEOUT_MS: 500,
    STATUS_FETCH_TIMEOUT_MS: 1500,
    ENDPOINTS: {
      LOGIN: '/api/mobile/login',
      STATUS: '/api/mobile/status',
      LEASE: '/api/mobile/lease',
      HEARTBEAT: '/api/mobile/heartbeat',
      CMD: '/api/mobile/cmd',
      STOP: '/api/mobile/stop',
      RESUME: '/api/mobile/resume',
      MODE: '/api/mobile/mode',
      CAMERA: '/api/mobile/camera.mjpg',
      MAP: '/api/mobile/map.png',
      AUDIO_START: '/api/mobile/audio/start',
      AUDIO_STOP: '/api/mobile/audio/stop',
      AUDIO_DOWNLOAD: '/api/mobile/audio/download'
    }
  };

  const state = {
    // Session & control
    authenticated: false,
    leaseOwned: false,
    stopped: true,
    mode: 'idle', // 'idle' | 'manual' | 'mapping'
    stackReady: false,
    rosConnected: false,
    competingSource: false,
    errorMessage: null,
    controlEpoch: 0,
    activeResumeToken: 0,

    // Joysticks & kinematics
    maxSpeedLinear: 0.08, // default 0.08 m/s, selectable 0.15 m/s
    maxSpeedLateral: 0.08,
    maxSpeedAngular: CONFIG.YAW_MAX_RAD_S, // <= 0.45 rad/s
    vx: 0,
    vy: 0,
    wz: 0,
    cmdSeq: 0,
    isCmdFlight: false,
    pendingCmd: null,
    hasActivePointers: false,
    activePointerCount: 0,
    cmdAbortController: null,
    isStatusPolling: false,

    // Viewport layout
    mainView: 'camera', // 'camera' | 'map'
    cameraConnected: false,
    mapAvailable: false,

    // Media & Hardware
    audioRecording: false,
    audioDurationSec: 0,
    audioDownloadAvailable: false,

    // Timers
    statusTimer: null,
    heartbeatTimer: null,
    cmdLoopTimer: null,
    mapRefreshTimer: null
  };

  // =========================================================================
  // DOM ELEMENT SELECTION
  // =========================================================================
  const dom = {
    // Chassis & wrapper
    stageWrapper: document.getElementById('stageWrapper'),
    iphoneChassis: document.getElementById('iphoneChassis'),
    btnModeFrame: document.getElementById('btnModeFrame'),
    btnModeFull: document.getElementById('btnModeFull'),
    btnOpenHelp: document.getElementById('btnOpenHelp'),
    infoModalBackdrop: document.getElementById('infoModalBackdrop'),
    btnCloseHelp: document.getElementById('btnCloseHelp'),

    // Viewports
    viewportCamera: document.getElementById('viewportCamera'),
    viewportMap: document.getElementById('viewportMap'),
    btnSwapViews: document.getElementById('btnSwapViews'),
    swapBtnText: document.getElementById('swapBtnText'),
    cameraStreamImg: document.getElementById('cameraStreamImg'),
    cameraOfflineState: document.getElementById('cameraOfflineState'),
    cameraStatusText: document.getElementById('cameraStatusText'),
    cameraLiveDot: document.getElementById('cameraLiveDot'),
    btnRetryCamera: document.getElementById('btnRetryCamera'),
    slamMapCanvas: document.getElementById('slamMapCanvas'),
    mapOfflineState: document.getElementById('mapOfflineState'),
    mapResolutionText: document.getElementById('mapResolutionText'),
    mapZoomControls: document.getElementById('mapZoomControls'),
    btnMapZoomIn: document.getElementById('btnMapZoomIn'),
    btnMapZoomOut: document.getElementById('btnMapZoomOut'),
    btnMapZoomFit: document.getElementById('btnMapZoomFit'),

    // Header pills & controls
    rosStatusPill: document.getElementById('rosStatusPill'),
    rosStatusLabel: document.getElementById('rosStatusLabel'),
    stackStatusPill: document.getElementById('stackStatusPill'),
    stackStatusLabel: document.getElementById('stackStatusLabel'),
    competingWarningPill: document.getElementById('competingWarningPill'),
    btnLeaseToggle: document.getElementById('btnLeaseToggle'),
    leaseBtnLabel: document.getElementById('leaseBtnLabel'),
    modeSelectorGroup: document.getElementById('modeSelectorGroup'),
    btnModeManual: document.getElementById('btnModeManual'),
    btnModeMapping: document.getElementById('btnModeMapping'),
    speedButtons: document.querySelectorAll('.speed-btn'),
    btnRobotAudio: document.getElementById('btnRobotAudio'),
    audioBtnLabel: document.getElementById('audioBtnLabel'),
    audioTimerBadge: document.getElementById('audioTimerBadge'),
    btnAudioDownload: document.getElementById('btnAudioDownload'),
    btnEmergencyStop: document.getElementById('btnEmergencyStop'),
    btnResumeMotion: document.getElementById('btnResumeMotion'),
    btnToggleSecondary: document.getElementById('btnToggleSecondary'),
    secondaryActionsBar: document.getElementById('secondaryActionsBar'),

    // Overlay & Joysticks
    controlsOverlay: document.getElementById('controlsOverlay'),
    podLeft: document.getElementById('podLeft'),
    podRight: document.getElementById('podRight'),
    joyBaseLeft: document.getElementById('joyBaseLeft'),
    joyKnobLeft: document.getElementById('joyKnobLeft'),
    joyBaseRight: document.getElementById('joyBaseRight'),
    joyKnobRight: document.getElementById('joyKnobRight'),
    readoutVx: document.getElementById('readoutVx'),
    readoutVy: document.getElementById('readoutVy'),
    readoutWz: document.getElementById('readoutWz'),
    latchedStopBanner: document.getElementById('latchedStopBanner'),
    unownedLeaseBanner: document.getElementById('unownedLeaseBanner'),
    poseTelemetryBadge: document.getElementById('poseTelemetryBadge'),
    poseCoordinates: document.getElementById('poseCoordinates'),

    // Auth PIN Modal
    authModalBackdrop: document.getElementById('authModalBackdrop'),
    authPinDisplay: document.getElementById('authPinDisplay'),
    pinDots: document.querySelectorAll('.pin-dot'),
    authErrorMsg: document.getElementById('authErrorMsg'),
    authKeypad: document.getElementById('authKeypad'),
    btnPinClear: document.getElementById('btnPinClear'),
    btnPinSubmit: document.getElementById('btnPinSubmit'),
    pinInputFallback: document.getElementById('pinInputFallback'),
    btnFallbackLogin: document.getElementById('btnFallbackLogin'),

    // Toast
    systemToast: document.getElementById('systemToast'),
    toastIcon: document.getElementById('toastIcon'),
    toastMsg: document.getElementById('toastMsg')
  };

  // Canvas 2D Rendering Context
  const mapCtx = dom.slamMapCanvas.getContext('2d');
  let currentMapImg = null;
  let mapImageGeneration = 0;
  let lastMapData = null;
  let lastPoseData = null;

  // =========================================================================
  // TOAST NOTIFICATIONS
  // =========================================================================
  let toastTimer = null;
  function showToast(msg, icon = 'ℹ️', duration = 3000) {
    if (!dom.systemToast) return;
    dom.toastMsg.textContent = msg;
    dom.toastIcon.textContent = icon;
    dom.systemToast.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => {
      dom.systemToast.classList.remove('show');
    }, duration);
  }

  // =========================================================================
  // SAFE API CLIENT & HTTP REQUEST WRAPPER WITH ABORT CONTROLLER TIMEOUT
  // =========================================================================
  async function apiFetch(endpoint, options = {}, timeoutMs = CONFIG.DEFAULT_FETCH_TIMEOUT_MS) {
    const controller = options.abortController || new AbortController();
    const timeoutId = setTimeout(() => {
      controller.abort();
    }, timeoutMs);

    const config = Object.assign({
      headers: {
        'Accept': 'application/json',
        'Content-Type': 'application/json'
      },
      credentials: 'same-origin', // Strict cookie session auth
      signal: controller.signal
    }, options);
    delete config.abortController;

    try {
      const response = await fetch(endpoint, config);
      clearTimeout(timeoutId);

      if (response.status === 401) {
        state.authenticated = false;
        openPinModal('Phiên làm việc hết hạn hoặc chưa xác thực');
        return { authenticated: false };
      }
      if (!response.ok) {
        const body = await response.json().catch(() => ({}));
        return { error: typeof body.detail === 'string' ? body.detail : `HTTP ${response.status}: ${response.statusText}`, httpStatus: response.status };
      }
      const data = await response.json();
      return data;
    } catch (err) {
      clearTimeout(timeoutId);
      const isAbort = err.name === 'AbortError';
      return {
        error: isAbort ? 'Quá thời gian chờ phản hồi (timeout)' : err.message,
        networkError: true,
        aborted: isAbort
      };
    }
  }

  // =========================================================================
  // PIN AUTHENTICATION
  // =========================================================================
  // Generation tracking to prevent stale in-flight status requests from overwriting resume/epochs
  let statusReqGeneration = 0;
  let activeStatusGeneration = 0;

  let enteredPin = '';

  function openPinModal(errMsg = '') {
    if (dom.authModalBackdrop.classList.contains('open')) return;
    enteredPin = '';
    updatePinDots();
    dom.authErrorMsg.textContent = errMsg;
    dom.authModalBackdrop.classList.add('open');
  }

  function closePinModal() {
    dom.authModalBackdrop.classList.remove('open');
    enteredPin = '';
    updatePinDots();
    dom.authErrorMsg.textContent = '';
  }

  function updatePinDots() {
    const dots = document.querySelectorAll('.pin-dot');
    dots.forEach((dot, index) => {
      if (index < enteredPin.length) {
        dot.classList.add('filled');
      } else {
        dot.classList.remove('filled');
      }
    });
  }

  async function submitPinLogin() {
    if (!enteredPin || enteredPin.length !== 6) {
      dom.authErrorMsg.style.color = '#f87171';
      dom.authErrorMsg.textContent = 'Mã PIN phải bao gồm đúng 6 chữ số';
      return;
    }

    dom.authErrorMsg.style.color = 'var(--accent-cyan)';
    dom.authErrorMsg.textContent = 'Đang xác thực...';
    const res = await apiFetch(CONFIG.ENDPOINTS.LOGIN, {
      method: 'POST',
      body: JSON.stringify({ pin: enteredPin })
    });

    if (res && res.authenticated) {
      state.authenticated = true;
      closePinModal();
      dom.cameraStreamImg.src = `${CONFIG.ENDPOINTS.CAMERA}?t=${Date.now()}`;
      showToast('Đăng nhập thành công', '✅');
      pollStatusImmediate();
    } else {
      dom.authErrorMsg.style.color = '#f87171';
      dom.authErrorMsg.textContent = (res && res.error) || 'Mã PIN không chính xác (yêu cầu 6 chữ số)';
      enteredPin = '';
      updatePinDots();
    }
  }

  // Keypad Click Listeners
  if (dom.authKeypad) {
    dom.authKeypad.addEventListener('click', (e) => {
      const btn = e.target.closest('.key-btn');
      if (!btn) return;

      const key = btn.dataset.key;
      if (key !== undefined) {
        if (enteredPin.length < 6) {
          enteredPin += key;
          updatePinDots();
          dom.authErrorMsg.textContent = '';
          if (enteredPin.length === 6) {
            submitPinLogin();
          }
        }
      }
    });
  }

  // Keyboard typing support for desktop / testing
  window.addEventListener('keydown', (e) => {
    if (!dom.authModalBackdrop.classList.contains('open')) return;
    if (e.target === dom.pinInputFallback) return;

    if (e.key >= '0' && e.key <= '9') {
      if (enteredPin.length < 6) {
        enteredPin += e.key;
        updatePinDots();
        dom.authErrorMsg.textContent = '';
        if (enteredPin.length === 6) {
          submitPinLogin();
        }
      }
    } else if (e.key === 'Backspace') {
      if (enteredPin.length > 0) {
        enteredPin = enteredPin.slice(0, -1);
        updatePinDots();
        dom.authErrorMsg.textContent = '';
      }
    } else if (e.key === 'Enter') {
      submitPinLogin();
    }
  });

  if (dom.btnPinClear) {
    dom.btnPinClear.addEventListener('click', () => {
      enteredPin = '';
      updatePinDots();
      dom.authErrorMsg.textContent = '';
    });
  }

  if (dom.btnPinSubmit) {
    dom.btnPinSubmit.addEventListener('click', submitPinLogin);
  }

  if (dom.btnFallbackLogin) {
    dom.btnFallbackLogin.addEventListener('click', () => {
      enteredPin = dom.pinInputFallback.value.trim();
      submitPinLogin();
    });
  }

  // =========================================================================
  // STATUS POLLING & HEARTBEAT ENGINE (Overlap & generation barrier protected)
  // =========================================================================
  async function pollStatus() {
    if (state.isStatusPolling) {
      return; // Avoid overlapping old responses
    }
    state.isStatusPolling = true;
    const currentGen = ++statusReqGeneration;

    try {
      const res = await apiFetch(CONFIG.ENDPOINTS.STATUS, { method: 'GET' }, CONFIG.STATUS_FETCH_TIMEOUT_MS);

      // Generation barrier: ignore if an operation (like STOP or RESUME) bumped generation
      if (currentGen < activeStatusGeneration) {
        return;
      }
      activeStatusGeneration = currentGen;

      if (!res || res.networkError) {
        if (!controlSocket || controlSocket.readyState !== WebSocket.OPEN || performance.now() - lastStreamFrame > 250) handleNetworkFailure();
        return;
      }

      if (res.authenticated === false) {
        state.authenticated = false;
        state.leaseOwned = false;
        state.stopped = true;
        resetJoysticksToZero();
        openPinModal('Phiên làm việc đã kết thúc hoặc chưa xác thực');
        updateStatusUI({
          ros_connected: false,
          stack_ready: false,
          competing_source: false,
          lease_owned: false,
          stopped: true,
          mode: state.mode || 'idle',
          map: { available: false },
          pose: null,
          audio: { recording: false, download_available: state.audioDownloadAvailable }
        });
        return;
      }

      if (res.authenticated === true) {
        state.authenticated = true;
        const prevLease = state.leaseOwned;
        const serverLease = (typeof res.lease_owned === 'boolean') ? res.lease_owned : (typeof res.owned === 'boolean' ? res.owned : false);
        state.leaseOwned = serverLease;
        res.lease_owned = serverLease;
        state.mode = res.mode || 'idle';
        state.stackReady = !!res.stack_ready;
        state.rosConnected = !!res.ros_connected;
        state.competingSource = !!res.competing_source;
        state.errorMessage = res.error || null;

        // On lease change (gain OR loss), reset joystick, monotonic seq, and invalidate active resumes/cmds
        if (prevLease !== state.leaseOwned) {
          state.cmdSeq = 0;
          state.stopped = true; // Lease gain or loss locally STOPs
          state.activeResumeToken++; // Invalidate pending resume
          resetJoysticksToZero();
        }

        if (typeof res.control_epoch === 'number') {
          if (res.control_epoch < state.controlEpoch) return;
          if (res.control_epoch > state.controlEpoch && !state.stopped) {
            state.stopped = true;
            resetJoysticksToZero();
          }
          // Never let an older epoch overwrite our current valid epoch
          if (res.control_epoch >= state.controlEpoch) {
            state.controlEpoch = res.control_epoch;
          }
        }

        // Backend stop latched check:
        // No automatic unlock on status alone after local STOP unless explicit successful current resume
        if (res.stopped) {
          state.stopped = true;
          resetJoysticksToZero();
        } else if (state.stopped) {
          // Local state is STOPPED: Never automatically unlock on status alone!
          // Preserve local stopped state in data passed to updateStatusUI
          res.stopped = true;
        }

        updateStatusUI(res);
      }
    } finally {
      state.isStatusPolling = false;
    }
  }

  function pollStatusImmediate() {
    pollStatus();
  }

  async function sendHeartbeat() {
    if (!state.authenticated || !state.leaseOwned) return;
    if (controlSocket && controlSocket.readyState === WebSocket.OPEN && controlSocket.bufferedAmount === 0) {
      controlSocket.send(JSON.stringify({type:'heartbeat'}));
      return;
    }

    // Refresh lease ownership; react fail-closed if lease lost or network error
    const res = await apiFetch(CONFIG.ENDPOINTS.HEARTBEAT, { method: 'POST', body: '{}' });
    if (!res || res.networkError) {
      if (!controlSocket || controlSocket.readyState !== WebSocket.OPEN || performance.now() - lastStreamFrame > 250) handleNetworkFailure();
      return;
    }
    if (res.authenticated === false) {
      state.authenticated = false;
      state.leaseOwned = false;
      state.stopped = true;
      resetJoysticksToZero();
      openPinModal('Phiên làm việc đã kết thúc hoặc chưa xác thực');
      return;
    }
    // Live heartbeat returns {"status": "ok", "owned": bool}
    const isOwned = (typeof res.owned === 'boolean') ? res.owned : ((typeof res.lease_owned === 'boolean') ? res.lease_owned : null);
    if (isOwned === false) {
      // Lease lost on heartbeat
      state.leaseOwned = false;
      state.stopped = true;
      state.cmdSeq = 0;
      state.activeResumeToken++;
      resetJoysticksToZero();
      pollStatusImmediate();
    } else if (isOwned === true) {
      state.leaseOwned = true;
    }
  }

  function startEngines() {
    clearInterval(state.statusTimer);
    clearInterval(state.heartbeatTimer);
    clearInterval(state.cmdLoopTimer);
    clearInterval(state.mapRefreshTimer);

    state.statusTimer = setInterval(pollStatus, CONFIG.STATUS_POLL_INTERVAL_MS);
    state.heartbeatTimer = setInterval(sendHeartbeat, CONFIG.HEARTBEAT_INTERVAL_MS);
    state.cmdLoopTimer = setInterval(cmdTransmitLoop, CONFIG.CMD_SEND_INTERVAL_MS);
    state.mapRefreshTimer = setInterval(refreshMapOccupancy, CONFIG.MAP_REFRESH_INTERVAL_MS);
  }

  // =========================================================================
  // VELOCITY COMMAND TRANSMISSION (Strict 50ms loop, max 1 in flight, live resend)
  // =========================================================================
  function scheduleMotion(vx, vy, wz) {
    state.vx = vx;
    state.vy = vy;
    state.wz = wz;
    state.pendingCmd = { vx, vy, wz };
  }

  let controlSocket = null;
  let streamTicket = null;
  let lastStreamFrame = 0;

  function streamFailure(message) {
    streamTicket = null;
    state.stopped = true;
    state.pendingCmd = null;
    resetJoysticksToZero();
    dom.latchedStopBanner.classList.remove('hidden');
    dom.podLeft.classList.add('disabled');
    dom.podRight.classList.add('disabled');
    showToast(message, '⚠️', 6000);
  }

  function connectControlStream() {
    if (!state.authenticated || (controlSocket && controlSocket.readyState < 2)) return;
    const socket = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/api/mobile/control`);
    controlSocket = socket;
    socket.onmessage = event => {
      if (socket !== controlSocket) return;
      const data = JSON.parse(event.data);
      lastStreamFrame = performance.now();
      streamTicket = data.ticket;
      if (data.control_epoch < state.controlEpoch) return;
      const epochChanged = data.control_epoch > state.controlEpoch;
      if (data.stopped || (epochChanged && !state.stopped) || data.status === 'rejected') {
        const reasons = {command_timeout:'Mất lệnh điều khiển quá 250 ms', lease_timeout:'Hết thời hạn quyền điều khiển', stack_not_ready:'ROS chưa sẵn sàng', stale_stream_frame:'Lệnh bị trễ trên mạng', control_disconnected:'Mất kết nối điều khiển'};
        const wasMoving = !state.stopped;
        state.stopped = true;
        state.pendingCmd = null;
        resetJoysticksToZero();
        dom.latchedStopBanner.classList.remove('hidden');
        dom.podLeft.classList.add('disabled');
        dom.podRight.classList.add('disabled');
        if (wasMoving) showToast(`Dừng an toàn: ${reasons[data.stop_reason] || data.error || data.stop_reason}`, '⚠️', 6000);
      }
      state.controlEpoch = data.control_epoch;
    };
    socket.onclose = () => {
      if (socket === controlSocket) streamFailure('Mất kết nối điều khiển — cần MỞ KHÓA lại');
    };
    socket.onerror = () => socket.close();
  }

  function cmdTransmitLoop() {
    connectControlStream();
    pollGamepadInput();
    // Only transmit if authenticated, lease owned, not stopped, and pointers currently held live
    if (!state.authenticated || !state.leaseOwned || state.stopped || (!state.hasActivePointers && !state.pendingCmd)) {
      return;
    }

    if (!controlSocket || controlSocket.readyState !== WebSocket.OPEN || !streamTicket ||
        performance.now() - lastStreamFrame > CONFIG.CONTROL_REPLY_TIMEOUT_MS) {
      streamFailure('Đường điều khiển bị trễ — đã khóa STOP');
      controlSocket?.close();
      return;
    }
    // A heartbeat/previous frame still being flushed is normal. Do not queue
    // another motion frame, but do not close a healthy socket for it either.
    // Retain only pendingCmd; the robot watchdog independently limits motion.
    if (controlSocket.bufferedAmount > 0) return;
    const payload = state.pendingCmd || { vx: state.vx, vy: state.vy, wz: state.wz };
    state.pendingCmd = null;
    state.cmdSeq++;
    controlSocket.send(JSON.stringify({...payload, seq:state.cmdSeq, epoch:state.controlEpoch, ticket:streamTicket}));
  }

  // =========================================================================
  // LEASE ACQUISITION & STOP / RESUME ACTIONS
  // =========================================================================
  async function toggleLease() {
    if (!state.authenticated) {
      openPinModal();
      return;
    }

    if (state.leaseOwned) {
      // Lease is already owned by this session.
      // Contract: POST /api/mobile/lease acquires ownership; no toggle release endpoint in spec.
      showToast('Phiên làm việc hiện đang nắm quyền điều khiển', '🔑');
      return;
    }

    const res = await apiFetch(CONFIG.ENDPOINTS.LEASE, { method: 'POST', body: '{}' });
    const acquired = res && (res.owned === true || res.lease_owned === true);
    if (acquired) {
      state.leaseOwned = true;
      state.stopped = true; // Gain of lease starts STOPPED
      state.cmdSeq = 0;
      state.activeResumeToken++;
      resetJoysticksToZero();
      showToast('Đã nhận quyền điều khiển', '🔑');
      pollStatusImmediate();
    } else {
      showToast((res && res.error) || 'Không thể chiếm quyền lúc này', '⚠️');
      pollStatusImmediate();
    }
  }

  async function executeEmergencyStop() {
    // STOP must set state.stopped synchronously BEFORE awaiting network, abort in-flight cmd,
    // and strictly document as software stop, not hardware emergency stop.
    state.stopped = true;
    state.activeResumeToken++; // Invalidate any in-flight or older resume response
    activeStatusGeneration = ++statusReqGeneration; // Generation barrier: prevent stale in-flight status requests from clearing STOP
    resetJoysticksToZero();

    // Abort any in-flight cmd request immediately
    if (state.cmdAbortController) {
      try {
        state.cmdAbortController.abort();
      } catch (e) {}
      state.cmdAbortController = null;
    }

    // Immediately reflect STOP visually on the interface without waiting for network
    dom.latchedStopBanner.classList.remove('hidden');
    dom.podLeft.classList.add('disabled');
    dom.podRight.classList.add('disabled');
    dom.btnResumeMotion.style.display = 'none';

    showToast('🛑 DỪNG KHẨN CẤP: Đã kích hoạt lệnh dừng phần mềm (Software Stop)', '🛑');

    // Send stop request to server
    const res = await apiFetch(CONFIG.ENDPOINTS.STOP, { method: 'POST', body: '{}' }, 2000);
    if (res && typeof res.control_epoch === 'number' && res.control_epoch >= state.controlEpoch) {
      state.controlEpoch = res.control_epoch;
    }
    pollStatusImmediate();
  }

  async function executeResume() {
    if (padCalibration) { showToast('Đang gán tay cầm: xe giữ STOP. Hoàn tất hoặc Hủy trước.', '🎮'); return; }
    if (inputSource === 'gamepad') {
      const check = readGamepad();
      if (!check.sample.neutral) {
        if (check.pad?.connected && !check.sample.valid && check.pad.mapping !== 'standard' && mappingFor(check.pad)===null) {
          // An unmapped device is a setup state, not a generic input error.
          // Keep STOP and expose the next action immediately at the unlock point.
          controllerProfile=/GameSir.?G8/i.test(check.pad.id)?'g8':'custom';
          document.getElementById('controllerProfile').value=controllerProfile;
          dom.secondaryActionsBar.classList.add('open');
          document.getElementById('btnCalibratePad').click();
          document.getElementById('btnCapturePad').scrollIntoView({block:'nearest'});
          showToast('Đã nhận tay cầm. Xe giữ STOP; làm theo hướng dẫn Ghi bước này trong bảng đang mở.', '🎮', 7000);
          return;
        }
        showToast(check.sample.valid ? `Chưa ở giữa: ${gamepadDetails(check.pad)}. Thả RT và đưa cần về giữa.` : check.message, '🎮', 12000);
        return;
      }
    }
    if (!controlSocket || controlSocket.readyState !== WebSocket.OPEN || !streamTicket || performance.now() - lastStreamFrame > 250) {
      connectControlStream();
      showToast('Đang kết nối đường điều khiển, vui lòng MỞ KHÓA lại', '⏳');
      return;
    }
    if (!state.leaseOwned) {
      showToast('Cần có quyền điều khiển (Lease) trước khi mở khóa', '⚠️');
      return;
    }
    if (!state.stackReady) {
      showToast('Driver stack chưa sẵn sàng để mở khóa di chuyển', '⏳');
      return;
    }

    const currentToken = ++state.activeResumeToken;
    const res = await apiFetch(CONFIG.ENDPOINTS.RESUME, { method: 'POST', body: '{}' });

    // Invalidate local async responses: If STOP occurred or lease changed while awaiting resume, reject response
    if (currentToken !== state.activeResumeToken) {
      return;
    }

    // Require strict res.stopped === false and valid integer epoch
    if (res && res.stopped === false && typeof res.control_epoch === 'number') {
      if (inputSource === 'gamepad' && !readGamepad().sample.neutral) {
        executeEmergencyStop();
        return;
      }
      state.controlEpoch = res.control_epoch;
      activeStatusGeneration = ++statusReqGeneration; // Generation barrier: advance so older status can't overwrite
      state.stopped = false;
      showToast('Đã mở khóa di chuyển. Cần gạt sẵn sàng.', '✅');
      pollStatusImmediate();
    } else {
      showToast((res && res.error) || 'Không thể mở khóa lúc này', '❌');
    }
  }

  async function setRobotMode(newMode) {
    if (!state.leaseOwned) {
      showToast('Cần nhận quyền điều khiển trước khi đổi chế độ', '⚠️');
      return;
    }
    if (!state.stopped) {
      showToast('Phải kích hoạt DỪNG (STOP) trước khi chuyển chế độ!', '⚠️');
      return;
    }

    showToast(`Đang khởi chạy chế độ: ${newMode.toUpperCase()}...`, '⚙️');
    const res = await apiFetch(CONFIG.ENDPOINTS.MODE, {
      method: 'POST',
      body: JSON.stringify({ mode: newMode })
    });

    if (res && !res.error) {
      state.mode = newMode;
      showToast(`Chế độ ${newMode.toUpperCase()} đã được kích hoạt`, '🚀');
      pollStatusImmediate();
    } else {
      showToast((res && res.error) || 'Khởi chạy chế độ thất bại', '❌');
    }
  }

  // =========================================================================
  // HARDWARE ROBOT MICROPHONE AUDIO CONTROL (ALSA arecord WAV)
  // =========================================================================
  async function toggleRobotAudio() {
    if (!state.authenticated) {
      openPinModal();
      return;
    }

    if (!state.audioRecording) {
      showToast('Yêu cầu robot bắt đầu thu âm từ mic phần cứng...', '🎙️');
      const res = await apiFetch(CONFIG.ENDPOINTS.AUDIO_START, { method: 'POST', body: '{}' });
      if (res && res.authenticated === false) {
        state.authenticated = false;
        openPinModal('Phiên làm việc hết hạn');
        return;
      }
      if (res && !res.error && (res.recording === true || (res.audio && res.audio.recording === true))) {
        state.audioRecording = true;
        showToast('Đang thu âm qua mic phần cứng camera robot (không dùng mic iPhone)', '🎙️');
        pollStatusImmediate();
      } else {
        showToast((res && res.error) || 'Lỗi micro robot ALSA', '❌');
      }
    } else {
      showToast('Đang dừng ghi âm và lưu tệp WAV trên robot...', '⏹️');
      const res = await apiFetch(CONFIG.ENDPOINTS.AUDIO_STOP, { method: 'POST', body: '{}' });
      if (res && res.authenticated === false) {
        state.authenticated = false;
        openPinModal('Phiên làm việc hết hạn');
        return;
      }
      if (res && !res.error) {
        // Use actual response.recording or response.audio.recording
        const isRec = (typeof res.recording === 'boolean') ? res.recording : (res.audio ? res.audio.recording : false);
        const hasDl = (typeof res.download_available === 'boolean') ? res.download_available : (res.audio ? res.audio.download_available : false);
        state.audioRecording = !!isRec;
        state.audioDownloadAvailable = !!hasDl;
        if (!state.audioRecording) {
          showToast('Bản thu đã sẵn sàng để tải xuống', '💾');
        }
        pollStatusImmediate();
      } else {
        showToast((res && res.error) || 'Lỗi khi dừng thu âm', '❌');
      }
    }
  }

  // =========================================================================
  // CAMERA STREAM & DISCONNECTION HANDLER
  // =========================================================================
  function initCamera() {
    dom.cameraStreamImg.onload = () => {
      state.cameraConnected = true;
      dom.cameraOfflineState.style.display = 'none';
      dom.cameraStreamImg.classList.remove('hidden');
      dom.cameraLiveDot.classList.remove('offline');
      dom.cameraStatusText.textContent = 'CAMERA TRỰC TIẾP';
    };

    dom.cameraStreamImg.onerror = () => {
      state.cameraConnected = false;
      dom.cameraOfflineState.style.display = 'flex';
      dom.cameraStreamImg.classList.add('hidden');
      dom.cameraLiveDot.classList.add('offline');
      dom.cameraStatusText.textContent = 'CAMERA MẤT TÍN HIỆU';
    };

    dom.btnRetryCamera.addEventListener('click', () => {
      showToast('Đang thử lại luồng Camera...', '🔄');
      dom.cameraStreamImg.src = `${CONFIG.ENDPOINTS.CAMERA}?t=${Date.now()}`;
    });
  }

  // =========================================================================
  // OCCUPANCY GRID 2D MAP, ZOOM/PAN & POSE RENDERING (Canvas)
  // =========================================================================
  const mapTransform = {
    scale: 1.0,
    panX: 0,
    panY: 0,
    minScale: 0.5,
    maxScale: 6.0
  };

  function zoomMap(factor) {
    const newScale = Math.min(mapTransform.maxScale, Math.max(mapTransform.minScale, mapTransform.scale * factor));
    mapTransform.scale = newScale;
    renderMapCanvas(currentMapImg, lastPoseData);
  }

  function resetMapTransform() {
    mapTransform.scale = 1.0;
    mapTransform.panX = 0;
    mapTransform.panY = 0;
    renderMapCanvas(currentMapImg, lastPoseData);
  }

  async function refreshMapOccupancy() {
    if (!state.authenticated) return;

    // Only fetch real map PNG if backend reports map available
    if (!state.mapAvailable) {
      renderMapCanvas(null, lastPoseData);
      return;
    }

    try {
      const generation = mapImageGeneration;
      const img = new Image();
      img.onload = () => {
        if (generation !== mapImageGeneration) return;
        currentMapImg = img;
        renderMapCanvas(currentMapImg, lastPoseData);
      };
      img.onerror = () => {
        if (generation !== mapImageGeneration) return;
        currentMapImg = null;
        renderMapCanvas(null, lastPoseData);
      };
      img.src = `${CONFIG.ENDPOINTS.MAP}?t=${Date.now()}`;
    } catch (e) {
      // Ignore failed frame
    }
  }

  function resizeCanvas() {
    const rect = dom.slamMapCanvas.getBoundingClientRect();
    if (rect.width > 0 && rect.height > 0) {
      const w = Math.round(rect.width * (window.devicePixelRatio || 1));
      const h = Math.round(rect.height * (window.devicePixelRatio || 1));
      if (dom.slamMapCanvas.width !== w) dom.slamMapCanvas.width = w;
      if (dom.slamMapCanvas.height !== h) dom.slamMapCanvas.height = h;
    }
  }

  const mapResizeObserver = new ResizeObserver(() => {
    resizeCanvas();
    renderMapCanvas(currentMapImg, lastPoseData);
  });
  mapResizeObserver.observe(dom.slamMapCanvas);

  function renderMapCanvas(mapImg, poseData) {
    const width = dom.slamMapCanvas.width;
    const height = dom.slamMapCanvas.height;
    if (width === 0 || height === 0) return;

    mapCtx.save();
    mapCtx.clearRect(0, 0, width, height);

    // Background grid
    mapCtx.fillStyle = '#080d16';
    mapCtx.fillRect(0, 0, width, height);

    // Render grid pattern
    mapCtx.strokeStyle = 'rgba(255, 255, 255, 0.05)';
    mapCtx.lineWidth = 1;
    const gridSize = 24 * (window.devicePixelRatio || 1);
    for (let x = 0; x < width; x += gridSize) {
      mapCtx.beginPath();
      mapCtx.moveTo(x, 0);
      mapCtx.lineTo(x, height);
      mapCtx.stroke();
    }
    for (let y = 0; y < height; y += gridSize) {
      mapCtx.beginPath();
      mapCtx.moveTo(0, y);
      mapCtx.lineTo(width, y);
      mapCtx.stroke();
    }

    // Apply Map Transform ONLY when Map is in Main View
    // In PiP mode, always fit to thumbnail (scale = 1, pan = 0)
    mapCtx.save();
    if (state.mainView === 'map') {
      const dpr = window.devicePixelRatio || 1;
      mapCtx.translate(width / 2 + mapTransform.panX * dpr, height / 2 + mapTransform.panY * dpr);
      mapCtx.scale(mapTransform.scale, mapTransform.scale);
      mapCtx.translate(-width / 2, -height / 2);
    }

    const mw = lastMapData?.width || mapImg?.naturalWidth || 1;
    const mh = lastMapData?.height || mapImg?.naturalHeight || 1;
    const fit = Math.min(width / mw, height / mh);
    const mapWidth = mw * fit, mapHeight = mh * fit;
    const offsetX = (width - mapWidth) / 2, offsetY = (height - mapHeight) / 2;
    // Occupancy cells remain square; grid resolution is not photographic detail.
    mapCtx.imageSmoothingEnabled = false;
    // Render OccupancyGrid image if valid
    if (mapImg && state.mapAvailable) {
      dom.mapOfflineState.style.display = 'none';
      mapCtx.drawImage(mapImg, offsetX, offsetY, mapWidth, mapHeight);
    } else {
      dom.mapOfflineState.style.display = 'flex';
    }

    // Render Robot Pose Footprint ONLY if pose is present, in frame 'map' and fresh (< 2.0s)
    if (poseData && poseData.frame === 'map' && poseData.age_s < 2.0 && state.mapAvailable && lastMapData) {
      const originX = (lastMapData.origin && lastMapData.origin[0]) || 0;
      const originY = (lastMapData.origin && lastMapData.origin[1]) || 0;
      const resolution = lastMapData.resolution || 0.05;

      const originYaw = lastMapData.origin?.[2] || 0;
      const dx = poseData.x - originX, dy = poseData.y - originY;
      const gx = Math.cos(originYaw) * dx + Math.sin(originYaw) * dy;
      const gy = -Math.sin(originYaw) * dx + Math.cos(originYaw) * dy;
      const px = offsetX + gx / resolution * fit;
      const py = offsetY + mapHeight - gy / resolution * fit;
      // Chassis dimensions from mecanum_base/urdf/agv.urdf (metres).
      const length = .28 / resolution * fit, breadth = .23 / resolution * fit;

      mapCtx.save();
      mapCtx.translate(px, py);
      mapCtx.rotate(-(poseData.yaw - originYaw));

      // Chassis footprint
      mapCtx.fillStyle = 'rgba(56, 189, 248, 0.85)';
      mapCtx.strokeStyle = '#ffffff';
      mapCtx.lineWidth = 1.5;
      mapCtx.beginPath();
      mapCtx.rect(-length / 2, -breadth / 2, length, breadth);
      mapCtx.fill();
      mapCtx.stroke();

      // Heading arrow
      mapCtx.fillStyle = '#f59e0b';
      mapCtx.beginPath();
      mapCtx.moveTo(length * .65, 0);
      mapCtx.lineTo(length * .15, -breadth * .3);
      mapCtx.lineTo(length * .15, breadth * .3);
      mapCtx.closePath();
      mapCtx.fill();

      mapCtx.restore();
    }

    mapCtx.restore(); // Restore map transform
    mapCtx.restore(); // Restore base context
  }

  // Multi-touch pinch & drag pan inside MAIN map only
  const activeMapPointers = new Map();
  let initialPinchDist = 0;
  let initialPinchScale = 1.0;
  let isMapDragging = false;
  let lastDragX = 0;
  let lastDragY = 0;

  dom.slamMapCanvas.addEventListener('pointerdown', (e) => {
    if (state.mainView !== 'map') return; // in PiP thumbnail, allow click to swap
    activeMapPointers.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (activeMapPointers.size === 1) {
      isMapDragging = true;
      lastDragX = e.clientX;
      lastDragY = e.clientY;
    } else if (activeMapPointers.size === 2) {
      isMapDragging = false;
      const [p1, p2] = Array.from(activeMapPointers.values());
      initialPinchDist = Math.hypot(p1.x - p2.x, p1.y - p2.y) || 1;
      initialPinchScale = mapTransform.scale;
    }

    try {
      dom.slamMapCanvas.setPointerCapture(e.pointerId);
    } catch (err) {}
    e.stopPropagation();
  });

  dom.slamMapCanvas.addEventListener('pointermove', (e) => {
    if (state.mainView !== 'map' || !activeMapPointers.has(e.pointerId)) return;
    activeMapPointers.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (activeMapPointers.size === 1 && isMapDragging) {
      const dx = e.clientX - lastDragX;
      const dy = e.clientY - lastDragY;
      lastDragX = e.clientX;
      lastDragY = e.clientY;
      mapTransform.panX += dx;
      mapTransform.panY += dy;
      renderMapCanvas(currentMapImg, lastPoseData);
    } else if (activeMapPointers.size === 2) {
      const [p1, p2] = Array.from(activeMapPointers.values());
      const currentDist = Math.hypot(p1.x - p2.x, p1.y - p2.y);
      const factor = currentDist / (initialPinchDist || 1);
      mapTransform.scale = Math.min(mapTransform.maxScale, Math.max(mapTransform.minScale, initialPinchScale * factor));
      renderMapCanvas(currentMapImg, lastPoseData);
    }
    e.stopPropagation();
  });

  function handleMapPointerEnd(e) {
    if (!activeMapPointers.has(e.pointerId)) return;
    try {
      dom.slamMapCanvas.releasePointerCapture(e.pointerId);
    } catch (err) {}
    activeMapPointers.delete(e.pointerId);

    if (activeMapPointers.size === 1) {
      const remaining = activeMapPointers.values().next().value;
      isMapDragging = true;
      lastDragX = remaining.x;
      lastDragY = remaining.y;
    } else if (activeMapPointers.size === 0) {
      isMapDragging = false;
    }
    e.stopPropagation();
  }

  dom.slamMapCanvas.addEventListener('pointerup', handleMapPointerEnd);
  dom.slamMapCanvas.addEventListener('pointercancel', handleMapPointerEnd);
  dom.slamMapCanvas.addEventListener('lostpointercapture', handleMapPointerEnd);

  dom.slamMapCanvas.addEventListener('wheel', (e) => {
    if (state.mainView !== 'map') return;
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.15 : 0.87;
    zoomMap(factor);
  }, { passive: false });

  // Map Zoom buttons (+, −, Fit)
  if (dom.btnMapZoomIn) {
    dom.btnMapZoomIn.addEventListener('click', (e) => {
      e.stopPropagation();
      zoomMap(1.3);
    });
  }
  if (dom.btnMapZoomOut) {
    dom.btnMapZoomOut.addEventListener('click', (e) => {
      e.stopPropagation();
      zoomMap(1 / 1.3);
    });
  }
  if (dom.btnMapZoomFit) {
    dom.btnMapZoomFit.addEventListener('click', (e) => {
      e.stopPropagation();
      resetMapTransform();
    });
  }

  // =========================================================================
  // MULTI-TOUCH POINTER CAPTURE JOYSTICKS
  // =========================================================================
  function createJoystickController(baseEl, knobEl, options) {
    let activePointerId = null;
    let baseRect = null;
    let centerX = 0;
    let centerY = 0;

    function handlePointerDown(e) {
      if (inputSource !== 'touch' || !state.authenticated || !state.leaseOwned || state.stopped) {
        return; // Locked out
      }
      if (activePointerId !== null) return;

      activePointerId = e.pointerId;
      try {
        baseEl.setPointerCapture(e.pointerId);
      } catch (err) {}

      state.activePointerCount++;
      state.hasActivePointers = state.activePointerCount > 0;

      baseRect = baseEl.getBoundingClientRect();
      centerX = baseRect.left + baseRect.width / 2;
      centerY = baseRect.top + baseRect.height / 2;

      processMove(e);
    }

    function handlePointerMove(e) {
      if (e.pointerId !== activePointerId) return;
      processMove(e);
    }

    function handlePointerEnd(e) {
      if (e.pointerId !== activePointerId) return;
      reset();
    }

    function reset() {
      const wasActive = activePointerId !== null;
      if (activePointerId !== null) {
        const pointerId = activePointerId;
        activePointerId = null;
        try {
          baseEl.releasePointerCapture(pointerId);
        } catch (err) {}
        state.activePointerCount = Math.max(0, state.activePointerCount - 1);
        state.hasActivePointers = state.activePointerCount > 0;
      }
      knobEl.style.transform = 'translate3d(0, 0, 0)';
      if (wasActive && options.onReset) options.onReset();

      // On pointer release: if this was the final finger releasing, send an immediate fresh ZERO
      // so motion does not coast for the 0.25s watchdog expiry window!
      if (wasActive && !state.hasActivePointers) {
        sendImmediateZeroCommand();
      }
    }

    function processMove(e) {
      const maxRadius = (baseEl.clientWidth / 2) - 18;
      const rawDx = e.clientX - centerX;
      const rawDy = e.clientY - centerY;

      let dx = rawDx;
      let dy = rawDy;

      // Lock vertical axis for Yaw-only stick
      if (options.lockVertical) {
        dy = rawDy * 0.1;
      }

      const dist = Math.hypot(dx, dy);
      if (dist > maxRadius) {
        const angle = Math.atan2(dy, dx);
        dx = Math.cos(angle) * maxRadius;
        dy = Math.sin(angle) * maxRadius;
      }

      knobEl.style.transform = `translate3d(${dx}px, ${dy}px, 0)`;

      // Normalization [-1.0, 1.0]
      const normX = dx / maxRadius;
      const normY = dy / maxRadius;

      if (options.onMove) {
        options.onMove(normX, normY);
      }
    }

    baseEl.addEventListener('pointerdown', handlePointerDown);
    baseEl.addEventListener('pointermove', handlePointerMove);
    baseEl.addEventListener('pointerup', handlePointerEnd);
    baseEl.addEventListener('pointercancel', handlePointerEnd);
    baseEl.addEventListener('lostpointercapture', handlePointerEnd);

    return { reset };
  }

  // Left translation stick (vx: forward/back, vy: left/right strafe)
  const leftJoy = createJoystickController(dom.joyBaseLeft, dom.joyKnobLeft, {
    lockVertical: false,
    onMove: (nx, ny) => {
      // Vector normalization & scale
      // Screen up (negative ny) is robot forward (+vx)
      // Screen left (negative nx) is robot strafe left (+vy)
      const {vx, vy} = MobileControlInput.scaleIntent({vx:-ny,vy:-nx,wz:0}, speedLimits());

      scheduleMotion(vx, vy, state.wz);
      updateReadoutChips();
    },
    onReset: () => {
      scheduleMotion(0, 0, state.wz);
      updateReadoutChips();
    }
  });

  // Right yaw stick (wz: turn left / turn right)
  const rightJoy = createJoystickController(dom.joyBaseRight, dom.joyKnobRight, {
    lockVertical: true,
    onMove: (nx, ny) => {
      // Screen left (negative nx) is turn counter-clockwise (+wz)
      const angularSpeed = state.maxSpeedAngular;
      let wz = -nx * angularSpeed;

      // Enforce yaw upper bound <= 0.45 rad/s
      if (Math.abs(wz) > CONFIG.YAW_MAX_RAD_S) {
        wz = Math.sign(wz) * CONFIG.YAW_MAX_RAD_S;
      }

      scheduleMotion(state.vx, state.vy, wz);
      updateReadoutChips();
    },
    onReset: () => {
      scheduleMotion(state.vx, state.vy, 0);
      updateReadoutChips();
    }
  });

  // Send an immediate fresh zero command when the final finger releases or on local STOP
  function sendImmediateZeroCommand() {
    if (!state.authenticated || !state.leaseOwned || state.stopped) {
      return;
    }
    scheduleMotion(0, 0, 0);
    cmdTransmitLoop(); // Queued behind any in-flight command; never races seq.
  }

  function resetJoysticksToZero() {
    leftJoy.reset();
    rightJoy.reset();
    state.activePointerCount = 0;
    state.hasActivePointers = false;
    state.pendingCmd = null; // No stale pending after release!
    state.vx = state.vy = state.wz = 0;
    updateReadoutChips();
  }

  function updateReadoutChips() {
    dom.readoutVx.textContent = (state.vx >= 0 ? '+' : '') + state.vx.toFixed(2);
    dom.readoutVy.textContent = (state.vy >= 0 ? '+' : '') + state.vy.toFixed(2);
    dom.readoutWz.textContent = (state.wz >= 0 ? '+' : '') + state.wz.toFixed(2);
  }

  // Multi-event Safety Resets: Window blur, tab hide, lease loss
  window.addEventListener('blur', () => { if (state.authenticated) executeEmergencyStop(); else resetJoysticksToZero(); });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) { if (state.authenticated) executeEmergencyStop(); else resetJoysticksToZero(); }
  });

  // =========================================================================
  // VIEWPORT SWAP LOGIC (CAMERA ↔ SLAM MAP)
  // =========================================================================
  function swapViewports() {
    if (state.mainView === 'camera') {
      state.mainView = 'map';
      dom.viewportCamera.classList.add('pip-mode');
      dom.viewportMap.classList.remove('pip-mode');
      dom.swapBtnText.textContent = 'Camera';
      showToast('Đã phóng to Bản đồ SLAM (Camera dạng góc nhỏ)', '🗺️');
    } else {
      state.mainView = 'camera';
      dom.viewportCamera.classList.remove('pip-mode');
      dom.viewportMap.classList.add('pip-mode');
      dom.swapBtnText.textContent = 'Bản đồ';
      showToast('Đã phóng to Camera FPV (Bản đồ dạng góc nhỏ)', '📹');
    }
    resizeCanvas();
    renderMapCanvas(currentMapImg, lastPoseData);
  }

  dom.btnSwapViews.addEventListener('click', swapViewports);
  dom.viewportCamera.addEventListener('click', () => {
    if (state.mainView !== 'camera') swapViewports();
  });
  dom.viewportMap.addEventListener('click', () => {
    if (state.mainView !== 'map') swapViewports();
  });

  // =========================================================================
  // SPEED SELECTOR
  // =========================================================================
  let mapsBusy = false;
  let savedMaps = [];
  const mapPanel=document.getElementById('mapManager');
  const mapMessage=document.getElementById('mapManagerStatus');
  async function mapRequest(path,body){
    const controller=new AbortController();const timer=setTimeout(()=>controller.abort(),45000);
    try{
      const response=await fetch('/api/mobile/maps'+path,{method:body?'POST':'GET',credentials:'same-origin',headers:{'Content-Type':'application/json'},...(body?{body:JSON.stringify(body)}:{}),signal:controller.signal});
      const result=await response.json();if(!response.ok)throw new Error(result.detail || `HTTP ${response.status}`);return result;
    }finally{clearTimeout(timer);}
  }
  function mapsSetBusy(value){mapsBusy=value;mapPanel.querySelectorAll('button:not(#btnCloseMaps):not(#btnBackFromMaps),input').forEach(el=>el.disabled=value);}
  function closeMaps(){mapPanel.hidden=true;document.getElementById('mapResetConfirm').hidden=true;document.getElementById('btnOpenMaps').focus();}
  async function refreshMaps(){
    const result=await mapRequest('');savedMaps=result.maps;
    const list=document.getElementById('savedMapList');list.replaceChildren();
    for(const map of savedMaps){const row=document.createElement('li');row.textContent=map.name+(map.available?'':' · thiếu/hỏng file (tên vẫn được giữ)');list.appendChild(row);}
    if(!savedMaps.length){const row=document.createElement('li');row.textContent='Chưa có map đã lưu';list.appendChild(row);}
  }
  document.getElementById('btnOpenMaps').addEventListener('click',async()=>{
    if(!mapPanel.hidden){closeMaps();return;}
    executeEmergencyStop();dom.secondaryActionsBar.classList.remove('open');mapPanel.hidden=false;mapPanel.scrollTop=0;mapMessage.textContent='Đang đọc map trên Pi…';
    try{await refreshMaps();mapMessage.textContent='Xe STOP. Chọn lưu map hiện tại hoặc quét lại.';}catch(error){mapMessage.textContent=error.message;}
  });
  document.getElementById('btnCloseMaps').addEventListener('click',closeMaps);
  document.getElementById('btnBackFromMaps').addEventListener('click',closeMaps);
  document.addEventListener('keydown',event=>{if(event.key==='Escape'&&!mapPanel.hidden)closeMaps();});
  document.getElementById('btnRefreshMaps').addEventListener('click',async()=>{try{await refreshMaps();mapMessage.textContent='Đã cập nhật danh sách.';}catch(error){mapMessage.textContent=error.message;}});
  document.getElementById('btnSaveMap').addEventListener('click',async()=>{
    if(mapsBusy)return;
    const name=document.getElementById('mapCustomName').value.normalize('NFC').trim();
    if(!name){mapMessage.textContent='Nhập tên map trước khi lưu.';return;}
    if(savedMaps.some(m=>m.name.normalize('NFC').toLocaleLowerCase()===name.toLocaleLowerCase())){mapMessage.textContent='Tên map đã tồn tại. Hãy chọn tên khác; không ghi đè.';return;}
    mapsSetBusy(true);mapMessage.textContent='Đang lưu map thật trên Pi…';
    try{await executeEmergencyStop();await mapRequest('',{name});await refreshMaps();mapMessage.textContent=`Đã lưu map “${name}” trên Pi.`;}catch(error){mapMessage.textContent=error.message;}finally{mapsSetBusy(false);}
  });
  document.getElementById('btnResetMap').addEventListener('click',()=>{document.getElementById('mapResetConfirm').hidden=false;});
  document.getElementById('btnCancelResetMap').addEventListener('click',()=>{document.getElementById('mapResetConfirm').hidden=true;});
  document.getElementById('btnConfirmResetMap').addEventListener('click',async()=>{
    if(mapsBusy)return;mapsSetBusy(true);mapMessage.textContent='Đang khởi động phiên SLAM mới…';
    mapImageGeneration++;
    currentMapImg=null;lastMapData=null;lastPoseData=null;state.mapAvailable=false;renderMapCanvas(null,null);
    try{await executeEmergencyStop();await mapRequest('/reset',{confirm:true});document.getElementById('mapResetConfirm').hidden=true;mapMessage.textContent='Đã bắt đầu phiên mới. Chờ map/stack sẵn sàng; xe vẫn STOP.';pollStatusImmediate();}catch(error){mapMessage.textContent=error.message;}finally{mapsSetBusy(false);}
  });
  let inputSource = 'touch';
  let sticksHidden = false;
  let padIdentity = null;
  let profile = 'gym';
  let profiles = {gym:{vx:.08,vy:.08,wz:.45},lab:{vx:.08,vy:.08,wz:.45}};
  const speedIds = {vx:'speedVx',vy:'speedVy',wz:'speedWz'};
  const padStatus = document.getElementById('gamepadStatus');
  let controllerProfile = 'auto';
  let padCalibration = null;
  let padMappings = {};
  let piProfiles = [];
  let profilesLoaded = false;
  let profilesLoading = false;
  let profilesRetryAt = 0;
  let restoredDevice = null;
  const customName = document.getElementById('customProfileName');
  const calibrationStatus = document.getElementById('padCalibrationStatus');
  try { padMappings = JSON.parse(localStorage.getItem('agv-controller-mappings-v1')) || {}; } catch (_) {}
  if (typeof padMappings!=='object' || Array.isArray(padMappings)) padMappings={};
  async function loadPiProfiles() {
    if(profilesLoaded || profilesLoading || performance.now()<profilesRetryAt || !state.authenticated || !state.stopped || padCalibration)return;
    profilesLoading=true;
    try {
      const result=await apiFetch('/api/mobile/controller-profiles');
      if(result && Array.isArray(result.profiles)){
        piProfiles=result.profiles;profilesLoaded=true;
        // Never change the active mapping while moving or while capturing.
        if(state.stopped && !padCalibration){
          for(const item of piProfiles){
            try {
              const [id,mapping,axes,buttons]=JSON.parse(item.mapping.device);
              const shape={id,mapping,axes:Array(axes),buttons:Array(buttons)};
              if(MobileControlInput.validateMapping(shape,item.mapping))padMappings[item.mapping.device]=item.mapping;
            }catch(_){}
          }
          calibrationStatus.textContent=`Đã tải ${piProfiles.length} Custom từ Pi. Mapping cũ trên điện thoại: bấm Lưu Custom lên Pi một lần.`;
        } else profilesLoaded=false;
      } else {profilesRetryAt=performance.now()+5000;calibrationStatus.textContent='Chưa tải được Custom từ Pi. Bản local vẫn giữ; sẽ thử lại khi STOP.';}
    } finally {profilesLoading=false;}
  }
  async function savePiProfile(pad, mapping) {
    if(!state.stopped || !state.leaseOwned || padCalibration || !MobileControlInput.validateMapping(pad,mapping)){
      calibrationStatus.textContent='Cần STOP, có quyền điều khiển và mapping đã gán trước khi lưu Custom.';return;
    }
    const name=customName.value.trim() || pad.id.slice(0,64);
    calibrationStatus.textContent='Đang lưu Custom lên Pi…';
    const result=await apiFetch('/api/mobile/controller-profiles',{method:'PUT',body:JSON.stringify({name,mapping})});
    if(!result?.profile){calibrationStatus.textContent='Lưu Pi thất bại. Mapping local vẫn giữ; bấm Lưu Custom lên Pi để thử lại.';return;}
    piProfiles=piProfiles.filter(p=>p.mapping.device!==mapping.device);piProfiles.push(result.profile);
    profilesLoaded=true;
    calibrationStatus.textContent=`Đã lưu Custom “${result.profile.name}” trên Pi. Mở lại sẽ tải theo đúng tay cầm; không tự mở khóa.`;
    if(state.stopped && !padCalibration){controllerProfile='custom';document.getElementById('controllerProfile').value='custom';customName.value=result.profile.name;restoredDevice=mapping.device;}
  }
  document.getElementById('btnSaveCustomProfile').addEventListener('click',()=>{
    executeEmergencyStop();
    const pad=readGamepad().pad;
    if(!pad){calibrationStatus.textContent='Kết nối tay cầm trước khi lưu.';return;}
    const m=padMappings[MobileControlInput.deviceKey(pad)] || mappingFor(pad);
    if(!m){calibrationStatus.textContent='Gán / kiểm tra cần, RT, B trước khi lưu Custom.';return;}
    savePiProfile(pad,m);
  });
  function mappingFor(pad) {
    if (!pad) return null;
    if (controllerProfile==='g8' && !/GameSir.?G8/i.test(pad.id)) return null;
    if (controllerProfile==='auto' && pad.mapping==='standard') return undefined;
    const saved=padMappings[MobileControlInput.deviceKey(pad)];
    return MobileControlInput.validateMapping(pad,saved) ? saved : null;
  }
  function sampleProfile(pad) {
    const mapping=mappingFor(pad);
    if (mapping===null) return {valid:false,neutral:false,stop:false};
    return MobileControlInput.sampleGamepad(pad,speedLimits(),mapping);
  }
  const captureSteps = ['Thả tất cả cần, RT và nút → Ghi bước này', 'Đẩy cần TRÁI sang TRÁI hết → giữ và Ghi', 'Thả cần, đẩy cần TRÁI lên TRƯỚC hết → giữ và Ghi', 'Thả cần trái, đẩy cần PHẢI sang TRÁI hết → giữ và Ghi', 'Thả hai cần, bóp RT HẾT → giữ và Ghi', 'Thả RT, chỉ bấm B (nút STOP) → giữ và Ghi', 'Thả tất cả về giữa, thả RT/B → Ghi để lưu'];
  function finishCapture(message) {
    padCalibration=null;calibrationStatus.textContent=message;
    document.getElementById('btnCapturePad').hidden=true;document.getElementById('btnCancelPad').hidden=true;
  }
  document.getElementById('controllerProfile').addEventListener('change',e=>{
    executeEmergencyStop();padIdentity=null;controllerProfile=e.target.value;
    finishCapture('Đã đổi profile và STOP. Mapping trống cần gán một lần cho đúng thiết bị.');
  });
  document.getElementById('btnCalibratePad').addEventListener('click',()=>{
    executeEmergencyStop();
    const pad=readGamepad().pad;
    if (!pad || !pad.connected) {calibrationStatus.textContent='Chưa thấy tay cầm. Bấm một nút rồi thử lại.';return;}
    if(controllerProfile==='g8' && !/GameSir.?G8/i.test(pad.id)){calibrationStatus.textContent='Thiết bị không phải GameSir G8; chọn Tùy chỉnh.';return;}
    padCalibration={device:MobileControlInput.deviceKey(pad),step:0,m:{device:MobileControlInput.deviceKey(pad)}};
    document.getElementById('btnCapturePad').hidden=false;document.getElementById('btnCancelPad').hidden=false;
    calibrationStatus.textContent='Xe giữ STOP · '+captureSteps[0];
  });
  document.getElementById('btnCancelPad').addEventListener('click',()=>{executeEmergencyStop();finishCapture('Đã hủy; xe vẫn STOP.');});
  document.getElementById('btnCapturePad').addEventListener('click',()=>{
    const c=padCalibration,pad=readGamepad().pad;
    if(!c)return;
    const fail=message=>{calibrationStatus.textContent=message+' · '+captureSteps[c.step];};
    if(!state.stopped || !pad?.connected || MobileControlInput.deviceKey(pad)!==c.device){executeEmergencyStop();finishCapture('Thiết bị thay đổi / mất kết nối. Hãy gán lại.');return;}
    const axes=Array.from(pad.axes),buttons=Array.from(pad.buttons,b=>b.value);
    if(!axes.every(v=>Number.isFinite(v)&&Math.abs(v)<=1)||!buttons.every(v=>Number.isFinite(v)&&v>=0&&v<=1)){fail('Dữ liệu không hợp lệ');return;}
    const m=c.m;
    if(c.step===0){
      if(buttons.some(v=>v>.05)){fail('Chưa thả hết nút/RT');return;}
      c.axes=axes;c.buttons=buttons;
    } else if(c.step<=3){
      const changed=axes.map((v,i)=>Math.abs(v-c.axes[i])>.7?i:-1).filter(i=>i>=0);
      if(changed.length!==1 || Math.abs(c.axes[changed[0]])>.12){fail('Chỉ đẩy đúng một trục, bắt đầu từ giữa');return;}
      const key=['x','y','yaw'][c.step-1],i=changed[0];
      if(['x','y','yaw'].some(k=>m[k]===i)){fail('Trục đã dùng ở bước trước');return;}
      m[key]=i;m[key+'Sign']=axes[i]<0?1:-1;
    } else if(c.step===4){
      if([m.x,m.y,m.yaw].some(i=>Math.abs(axes[i])>.12)){fail('Thả hai cần về giữa trước');return;}
      const bs=buttons.map((v,i)=>v-c.buttons[i]>.7?i:-1).filter(i=>i>=0);
      const as=axes.map((v,i)=>![m.x,m.y,m.yaw].includes(i)&&Math.abs(v-c.axes[i])>.7?i:-1).filter(i=>i>=0);
      if(bs.length===1)m.rt={kind:'button',index:bs[0],rest:c.buttons[bs[0]],full:buttons[bs[0]]};
      else if(bs.length===0&&as.length===1)m.rt={kind:'axis',index:as[0],rest:c.axes[as[0]],full:axes[as[0]]};
      else {fail('Chỉ bóp RT; chưa xác định được một tín hiệu ga');return;}
    } else if(c.step===5){
      const bs=buttons.map((v,i)=>v>.7?i:-1).filter(i=>i>=0);
      if(bs.length!==1 || (m.rt.kind==='button'&&bs[0]===m.rt.index)){fail('Thả RT và chỉ bấm B');return;}
      m.stop=bs[0];
    } else {
      if(!MobileControlInput.sampleGamepad(pad,speedLimits(),m).neutral){fail('Chưa về giữa / chưa thả RT hoặc B');return;}
      padMappings[c.device]=m;
      try {localStorage.setItem('agv-controller-mappings-v1',JSON.stringify(padMappings));}catch(_){}
      finishCapture('Đã lưu mapping theo thiết bị. Xe vẫn STOP.');
      savePiProfile(pad,m);return;
    }
    c.step++;calibrationStatus.textContent='Xe giữ STOP · '+captureSteps[c.step];
  });
  try {
    const saved = JSON.parse(localStorage.getItem('agv-speed-profiles-v1'));
    if (saved) for (const key of ['gym','lab']) {
      const valid = MobileControlInput.validateSettings(saved[key]);
      if (valid) profiles[key] = valid;
    }
  } catch (_) { /* Storage unavailable or invalid: retain conservative defaults. */ }
  function speedLimits() { return {vx:state.maxSpeedLinear,vy:state.maxSpeedLateral,wz:state.maxSpeedAngular}; }
  function displaySpeedSettings() {
    for (const [key,id] of Object.entries(speedIds)) {
      document.getElementById(id).value = speedLimits()[key];
      document.getElementById(id+'Value').textContent = speedLimits()[key].toFixed(2)+(key==='wz'?' rad/s':' m/s');
    }
  }
  function applySpeedSettings(settings) {
    executeEmergencyStop();
    state.maxSpeedLinear=settings.vx;state.maxSpeedLateral=settings.vy;state.maxSpeedAngular=settings.wz;
    profiles[profile]={...settings};
    try {localStorage.setItem('agv-speed-profiles-v1',JSON.stringify(profiles));} catch (_) {}
    displaySpeedSettings();
  }
  function readGamepad() {
    try {
      if (!navigator.getGamepads) return {sample:{valid:false,neutral:false},message:'Chrome cần HTTPS tin cậy để đọc Xbox. Cảm ứng vẫn dùng được.'};
      const pads=Array.from(navigator.getGamepads());
      const pad=padIdentity ? pads.find(p=>p && `${p.index}:${p.id}`===padIdentity) : pads.find(p=>p?.connected);
      if(pad && profilesLoaded && state.stopped && !padCalibration){
        const key=MobileControlInput.deviceKey(pad);
        if(restoredDevice!==key){
          const saved=piProfiles.find(p=>p.mapping.device===key && MobileControlInput.validateMapping(pad,p.mapping));
          if(saved){controllerProfile='custom';document.getElementById('controllerProfile').value='custom';customName.value=saved.name;}
          restoredDevice=key;
        }
      }
      const sample=sampleProfile(pad);
      return {pad,sample,message:!pad?`Chrome chưa trả thiết bị (slots=${pads.length}, secure=${window.isSecureContext}). Cắm OTG rồi bấm A; chưa xác định nguyên nhân.`:!sample.valid?(mappingFor(pad)===null?`Đã nhận ${pad.id}. Chưa gán cần/RT/B; bấm MỞ KHÓA để mở hướng dẫn gán. Xe STOP.`:`Dữ liệu tay cầm không hợp lệ: ${gamepadDetails(pad)}. Xe STOP.`):`Đã nhận ${gamepadDetails(pad)} · B STOP`};
    } catch (error) {return {sample:{valid:false,neutral:false},message:`Lỗi đọc Xbox: ${error.name}: ${error.message}`};}
  }
  function gamepadDetails(pad) {
    const number = value => typeof value==='number' && Number.isFinite(value) ? value.toFixed(2) : '?';
    return `${pad.id} | mapping=${pad.mapping || '(trống)'} | axes=${Array.from(pad.axes || []).map(number).join(',')} | buttons=${pad.buttons?.length || 0} | đang bấm=${Array.from(pad.buttons||[]).map((b,i)=>b.value>.05?`${i}:${number(b.value)}`:'').filter(Boolean).join(',') || 'không'} | RT[7]=${number(pad.buttons?.[7]?.value)}`;
  }
  function pollGamepadInput() {
    loadPiProfiles();
    if(padCalibration){
      const p=readGamepad().pad;
      if(p?.connected && MobileControlInput.deviceKey(p)===padCalibration.device)padStatus.textContent=gamepadDetails(p);
      else finishCapture('Mất kết nối / đổi thiết bị; gán lại. Xe STOP.');
      if(!state.stopped)executeEmergencyStop();
      return;
    }
    if (inputSource !== 'gamepad') {
      // STOP is not a motion source: allow B on any valid standard pad even
      // while touch owns motion. No gamepad axes enter the touch command lane.
      try {
        const stop = Array.from(navigator.getGamepads?.() || []).some(p=>sampleProfile(p).stop);
        if (stop && !state.stopped && state.authenticated) executeEmergencyStop();
      } catch (_) { /* Unsupported gamepad cannot prevent touch STOP. */ }
      return;
    }
    const result=readGamepad();padStatus.textContent=result.message;
    if (!result.sample.valid || document.hidden) {
      if (!state.stopped) executeEmergencyStop();
      padIdentity=null;
      return;
    }
    const identity=`${result.pad.index}:${result.pad.id}`;
    if (padIdentity && identity!==padIdentity) {executeEmergencyStop();return;}
    padIdentity=identity;
    if (result.sample.stop) {if (!state.stopped) executeEmergencyStop();return;}
    if (state.stopped || !state.leaseOwned || !state.authenticated) return;
    const c=result.sample.command;
    scheduleMotion(c.vx,c.vy,c.wz);updateReadoutChips();
  }
  window.addEventListener('gamepaddisconnected',()=>{if(inputSource==='gamepad'){padIdentity=null;executeEmergencyStop();}});
  function updateStickVisibility() {
    dom.iphoneChassis.classList.toggle('sticks-hidden',sticksHidden);
    const button=document.getElementById('btnToggleSticks');button.textContent=sticksHidden?'Hiện cần':'Ẩn cần';button.setAttribute('aria-pressed',String(sticksHidden));
  }
  for (const source of ['touch','gamepad']) document.getElementById(source==='touch'?'btnInputTouch':'btnInputGamepad').addEventListener('click',()=>{
    executeEmergencyStop();inputSource=source;padIdentity=null;sticksHidden=source==='gamepad';updateStickVisibility();
    for (const [id,selected] of [['btnInputTouch',source==='touch'],['btnInputGamepad',source==='gamepad']]) {
      document.getElementById(id).classList.toggle('active',selected);document.getElementById(id).setAttribute('aria-pressed',String(selected));
    }
    if(source==='gamepad') pollGamepadInput();
  });
  document.getElementById('btnToggleSticks').addEventListener('click',()=>{
    // Hiding an active touch input must stop it; hiding gamepad overlays does not change source.
    if(inputSource==='touch')executeEmergencyStop();
    sticksHidden=!sticksHidden;updateStickVisibility();
  });
  for (const [key,id] of Object.entries(speedIds)) {
    const input=document.getElementById(id);
    input.addEventListener('input',()=>{if(!state.stopped)executeEmergencyStop();document.getElementById(id+'Value').textContent=Number(input.value).toFixed(2)+(key==='wz'?' rad/s':' m/s');});
    input.addEventListener('change',()=>{
      const valid=MobileControlInput.validateSettings({...speedLimits(),[key]:Number(input.value)});
      if(valid)applySpeedSettings(valid);
    });
  }
  document.getElementById('speedProfile').addEventListener('change',e=>{profile=e.target.value;applySpeedSettings(profiles[profile]);});
  // Persisted limits are not auto-armed; page always starts STOPPED, using the GYM slot.
  state.maxSpeedLinear=profiles.gym.vx;state.maxSpeedLateral=profiles.gym.vy;state.maxSpeedAngular=profiles.gym.wz;
  displaySpeedSettings();
  dom.speedButtons.forEach(btn => {
    btn.addEventListener('click', () => {
      dom.speedButtons.forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      applySpeedSettings({vx:Number(btn.dataset.speed),vy:Number(btn.dataset.speed),wz:state.maxSpeedAngular});
      showToast(`Tốc độ tối đa: ${state.maxSpeedLinear} m/s`, '⚡');
    });
  });

  // =========================================================================
  // UI STATUS SYNCHRONIZATION
  // =========================================================================
  function updateStatusUI(data) {
    // ROS Connection Pill
    if (data.ros_connected) {
      dom.rosStatusPill.className = 'status-indicator-pill online';
      dom.rosStatusLabel.textContent = 'ROS: ĐÃ KẾT NỐI';
    } else {
      dom.rosStatusPill.className = 'status-indicator-pill offline';
      dom.rosStatusLabel.textContent = 'ROS: MẤT KẾT NỐI';
    }

    // Driver / Stack Readiness
    if (data.stack_ready) {
      dom.stackStatusPill.className = 'status-indicator-pill online';
      dom.stackStatusLabel.textContent = 'STACK: SẴN SÀNG';
    } else {
      dom.stackStatusPill.className = 'status-indicator-pill standby';
      dom.stackStatusLabel.textContent = 'STACK: CHỜ';
    }

    // Competing source
    if (data.competing_source) {
      dom.competingWarningPill.style.display = 'inline-flex';
    } else {
      dom.competingWarningPill.style.display = 'none';
    }

    // Control Lease
    if (data.lease_owned) {
      dom.btnLeaseToggle.className = 'lease-control-btn owned';
      dom.btnLeaseToggle.disabled = true;
      dom.leaseBtnLabel.textContent = 'Có quyền';
      dom.unownedLeaseBanner.style.display = 'none';
    } else {
      dom.btnLeaseToggle.className = 'lease-control-btn unowned';
      dom.btnLeaseToggle.disabled = false;
      dom.leaseBtnLabel.textContent = 'Chiếm quyền';
      dom.unownedLeaseBanner.style.display = 'inline-block';
      resetJoysticksToZero();
    }

    // Latched STOP & RESUME Button
    if (data.stopped) {
      dom.latchedStopBanner.classList.remove('hidden');
      if (data.lease_owned && data.stack_ready) {
        dom.btnResumeMotion.style.display = 'inline-flex';
      } else {
        dom.btnResumeMotion.style.display = 'none';
      }
      dom.podLeft.classList.add('disabled');
      dom.podRight.classList.add('disabled');
      resetJoysticksToZero();
    } else {
      dom.latchedStopBanner.classList.add('hidden');
      dom.btnResumeMotion.style.display = 'none';
      if (data.lease_owned) {
        dom.podLeft.classList.remove('disabled');
        dom.podRight.classList.remove('disabled');
      }
    }

    // Mode Selector (manual / mapping)
    if (data.mode === 'mapping') {
      dom.btnModeMapping.classList.add('active');
      dom.btnModeManual.classList.remove('active');
    } else if (data.mode === 'manual') {
      dom.btnModeManual.classList.add('active');
      dom.btnModeMapping.classList.remove('active');
    }

    // Mode switching only allowed when owner and STOPPED
    if (data.lease_owned && data.stopped) {
      dom.modeSelectorGroup.classList.remove('disabled');
    } else {
      dom.modeSelectorGroup.classList.add('disabled');
    }

    // Hardware Audio Status - strictly reflecting server data.audio fields
    if (data.audio) {
      state.audioRecording = !!data.audio.recording;
      if (state.audioRecording) {
        dom.btnRobotAudio.classList.add('recording');
        dom.audioBtnLabel.textContent = 'Đang thu mic robot';
        dom.audioTimerBadge.style.display = 'inline-flex';
        const serverDuration = typeof data.audio.duration_s === 'number' ? data.audio.duration_s : 0;
        const mins = Math.floor(serverDuration / 60);
        const secs = Math.floor(serverDuration % 60);
        dom.audioTimerBadge.textContent = `${String(mins).padStart(2, '0')}:${String(secs).padStart(2, '0')}`;
      } else {
        dom.btnRobotAudio.classList.remove('recording');
        dom.audioBtnLabel.textContent = 'Mic robot';
        dom.audioTimerBadge.style.display = 'none';
      }

      if (data.audio.download_available) {
        dom.btnAudioDownload.style.display = 'inline-flex';
      } else {
        dom.btnAudioDownload.style.display = 'none';
      }

      if (data.audio.error) {
        dom.btnRobotAudio.title = `Lỗi micro robot: ${data.audio.error}`;
      }
    }

    // Map & Pose
    if (data.map) {
      lastMapData = data.map;
      state.mapAvailable = !!data.map.available;
      if (state.mapAvailable) {
        dom.mapResolutionText.textContent = `Độ phân giải: ${data.map.resolution}m · ${data.map.width}×${data.map.height}`;
      } else {
        dom.mapResolutionText.textContent = 'Chưa có bản đồ';
      }
    }

    if (data.pose && data.pose.frame === 'map' && data.pose.age_s < 2.0) {
      lastPoseData = data.pose;
      dom.poseTelemetryBadge.style.display = 'flex';
      const yawDeg = (data.pose.yaw * 180 / Math.PI).toFixed(1);
      dom.poseCoordinates.textContent = `x: ${data.pose.x.toFixed(2)}m  y: ${data.pose.y.toFixed(2)}m  θ: ${yawDeg}°`;
    } else {
      dom.poseTelemetryBadge.style.display = 'none';
    }
  }

  // =========================================================================
  // ACTIONS BINDING
  // =========================================================================
  dom.btnLeaseToggle.addEventListener('click', toggleLease);
  dom.btnEmergencyStop.addEventListener('click', executeEmergencyStop);
  dom.btnResumeMotion.addEventListener('click', (event) => {
    executeResume();
    if (padCalibration) event.stopPropagation(); // Keep newly opened setup visible; ordinary resume retains outside-click behavior.
  });
  dom.btnRobotAudio.addEventListener('click', toggleRobotAudio);

  dom.btnModeManual.addEventListener('click', () => setRobotMode('manual'));
  dom.btnModeMapping.addEventListener('click', () => setRobotMode('mapping'));

  document.getElementById('btnCloseSettings').addEventListener('click',()=>{dom.secondaryActionsBar.classList.remove('open');dom.btnToggleSecondary.classList.remove('active');dom.btnToggleSecondary.focus();});
  document.addEventListener('keydown',event=>{if(event.key==='Escape'){dom.secondaryActionsBar.classList.remove('open');dom.btnToggleSecondary.classList.remove('active');}});
  // Secondary actions drawer toggle
  if (dom.btnToggleSecondary && dom.secondaryActionsBar) {
    dom.btnToggleSecondary.addEventListener('click', (e) => {
      e.stopPropagation();
      mapPanel.hidden=true;
      dom.secondaryActionsBar.classList.toggle('open');
      if(dom.secondaryActionsBar.classList.contains('open'))dom.secondaryActionsBar.scrollTop=0;
      dom.btnToggleSecondary.classList.toggle('active');
    });
    document.addEventListener('click', (e) => {
      if (dom.secondaryActionsBar.classList.contains('open')) {
        if (!dom.secondaryActionsBar.contains(e.target) && e.target !== dom.btnToggleSecondary && !dom.btnToggleSecondary.contains(e.target)) {
          dom.secondaryActionsBar.classList.remove('open');
          dom.btnToggleSecondary.classList.remove('active');
        }
      }
    });
  }

  // Desktop Frame / Fullscreen Toggles
  if (dom.btnModeFrame) {
    dom.btnModeFrame.addEventListener('click', () => {
      dom.stageWrapper.classList.remove('fullscreen-mode');
      dom.btnModeFrame.classList.add('active');
      dom.btnModeFull.classList.remove('active');
      resizeCanvas();
    });
  }

  if (dom.btnModeFull) {
    dom.btnModeFull.addEventListener('click', () => {
      dom.stageWrapper.classList.add('fullscreen-mode');
      dom.btnModeFull.classList.add('active');
      dom.btnModeFrame.classList.remove('active');
      resizeCanvas();
      showToast('Đã kích hoạt toàn màn hình');
    });
  }

  if (dom.btnOpenHelp) {
    dom.btnOpenHelp.addEventListener('click', () => {
      dom.infoModalBackdrop.classList.add('open');
    });
  }

  if (dom.btnCloseHelp) {
    dom.btnCloseHelp.addEventListener('click', () => {
      dom.infoModalBackdrop.classList.remove('open');
    });
  }

  if (dom.infoModalBackdrop) {
    dom.infoModalBackdrop.addEventListener('click', (e) => {
      if (e.target === dom.infoModalBackdrop) {
        dom.infoModalBackdrop.classList.remove('open');
      }
    });
  }

  // Fail closed honest disconnected on network / fetch failures - latch locally, no stale green
  function handleNetworkFailure() {
    state.rosConnected = false;
    state.stackReady = false;
    state.leaseOwned = false;
    state.stopped = true; // Latch stop locally
    state.activeResumeToken++; // Invalidate any pending resume
    state.mapAvailable = false;
    lastMapData = null;
    lastPoseData = null;
    resetJoysticksToZero();

    updateStatusUI({
      ros_connected: false,
      stack_ready: false,
      competing_source: false,
      lease_owned: false,
      stopped: true,
      mode: state.mode || 'idle',
      map: { available: false },
      pose: null,
      audio: { recording: false, download_available: state.audioDownloadAvailable }
    });
    renderMapCanvas(null, null);
  }

  // =========================================================================
  // BOOTSTRAP APPLICATION & VIEWPORT SYNC
  // =========================================================================
  function syncVisualViewport() {
    if (window.visualViewport) {
      const vvh = window.visualViewport.height;
      const vvw = window.visualViewport.width;
      document.documentElement.style.setProperty('--vvh', `${vvh}px`);
      document.documentElement.style.setProperty('--vvw', `${vvw}px`);
    }
  }
  if (window.visualViewport) {
    window.visualViewport.addEventListener('resize', () => {
      syncVisualViewport();
      resizeCanvas();
      renderMapCanvas(currentMapImg, lastPoseData);
    });
    window.visualViewport.addEventListener('scroll', syncVisualViewport);
    syncVisualViewport();
  }

  window.addEventListener('resize', () => {
    syncVisualViewport();
    resizeCanvas();
    renderMapCanvas(currentMapImg, lastPoseData);
  });

  window.addEventListener('DOMContentLoaded', () => {
    resizeCanvas();
    initCamera();
    startEngines();
    // Initial status probe
    pollStatusImmediate();
  });

})();
