/**
 * AGV Mecanum Web SCADA - Main Application Controller
 * Manages WebSockets, UI Tabs, Racks Matrix, Commissioning Modules, and E-Stop.
 */

document.addEventListener("DOMContentLoaded", () => {
  // 1. Initialize Subsystems
  const canvasMap = new CanvasMap("mapCanvas");
  const dpad = new MecanumDPad("dpadContainer");
  const digitalTwin = new DigitalTwinXYZ("twinCanvas");

  window.canvasMap = canvasMap;
  window.digitalTwin = digitalTwin;
  window.dpad = dpad;

  // D-Pad Toggle handler
  const btnToggleDpad = document.getElementById("btnToggleDpad");
  const dpadStateText = document.getElementById("dpadStateText");

  function updateDpadButtonUI(isVisible) {
    if (!btnToggleDpad || !dpadStateText) return;
    if (isVisible) {
      dpadStateText.innerText = "BẬT";
      dpadStateText.style.color = "var(--accent-cyan)";
      btnToggleDpad.style.borderColor = "var(--accent-cyan)";
    } else {
      dpadStateText.innerText = "TẮT";
      dpadStateText.style.color = "var(--text-dim)";
      btnToggleDpad.style.borderColor = "rgba(255,255,255,0.15)";
    }
    localStorage.setItem("scada_dpad_visible", isVisible ? "true" : "false");
  }

  if (btnToggleDpad) {
    btnToggleDpad.addEventListener("click", () => {
      const isVis = dpad.toggle();
      updateDpadButtonUI(isVis);
    });
  }

  window.onDpadVisibilityChange = (isVisible) => {
    updateDpadButtonUI(isVisible);
  };

  // Restore saved D-pad state (default to true)
  const savedDpadState = localStorage.getItem("scada_dpad_visible");
  if (savedDpadState === "false") {
    dpad.hide();
    updateDpadButtonUI(false);
  }

  // SPEED MULTIPLIER CONFIGURATION
  window.speedMultiplier = 1.0;
  const speedButtons = document.querySelectorAll(".speed-btn");
  speedButtons.forEach((btn) => {
    btn.addEventListener("click", () => {
      speedButtons.forEach((b) => {
        b.classList.remove("scada-btn-success");
        b.style.borderColor = "";
      });
      btn.classList.add("scada-btn-success");
      const scale = parseFloat(btn.dataset.scale || "1.0");
      window.speedMultiplier = scale;
      if (window.showToast) {
        window.showToast(`⚡ Chế độ công suất: ${btn.innerText.trim()} (Tỉ lệ: ${scale}x)`);
      }
    });
  });

  // GAMEPAD API INTEGRATION
  const gamepadPill = document.getElementById("gamepadPill");
  let lastGamepadCmdTime = 0;
  let wasGamepadMoving = false;

  function pollGamepad() {
    const gamepads = navigator.getGamepads ? navigator.getGamepads() : [];
    let activePad = null;
    for (let i = 0; i < gamepads.length; i++) {
      if (gamepads[i] && gamepads[i].connected) {
        activePad = gamepads[i];
        break;
      }
    }

    if (activePad) {
      if (gamepadPill) {
        gamepadPill.style.display = "flex";
        gamepadPill.title = `Gamepad kết nối: ${activePad.id}`;
      }

      const now = Date.now();
      if (now - lastGamepadCmdTime > 90) {
        // Read axes
        // Axis 0: Left stick horizontal (Strafe Y: -1 left, +1 right)
        // Axis 1: Left stick vertical (Forward X: -1 up, +1 down)
        // Axis 2 or 5: Right stick horizontal (Rotate Wz)
        let rawVx = -(activePad.axes[1] || 0); // Invert so stick up = +vx
        let rawVy = -(activePad.axes[0] || 0); // Invert so stick left = +vy (standard ROS)
        let rawWz = -(activePad.axes[2] || activePad.axes[5] || 0);

        // Deadband filter
        const mult = window.speedMultiplier || 1.0;
        const deadband = 0.15;
        let vx = Math.abs(rawVx) > deadband ? rawVx * 0.28 * mult : 0.0;
        let vy = Math.abs(rawVy) > deadband ? rawVy * 0.28 * mult : 0.0;
        let wz = Math.abs(rawWz) > deadband ? rawWz * 0.45 * mult : 0.0;

        if (vx !== 0.0 || vy !== 0.0 || wz !== 0.0) {
          fetch("/api/cmd_vel", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              vx: Number(vx.toFixed(3)),
              vy: Number(vy.toFixed(3)),
              wz: Number(wz.toFixed(3)),
            }),
          }).catch(() => {});
          wasGamepadMoving = true;
          lastGamepadCmdTime = now;
        } else if (wasGamepadMoving) {
          // Send explicit STOP when returning to neutral
          fetch("/api/cmd_vel", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ vx: 0.0, vy: 0.0, wz: 0.0 }),
          }).catch(() => {});
          wasGamepadMoving = false;
          lastGamepadCmdTime = now;
        }

        // Gamepad Buttons:
        // Button 0 (A): Toggle clamp
        // Button 12 (D-pad up): Lift Up
        // Button 13 (D-pad down): Lift Down
        if (activePad.buttons[0]?.pressed && !activePad.prevBtnA) {
          digitalTwin.toggleClamp();
        }
        activePad.prevBtnA = activePad.buttons[0]?.pressed;

        if (activePad.buttons[12]?.pressed) {
          digitalTwin.setZ(digitalTwin.targetZ + 0.05);
        } else if (activePad.buttons[13]?.pressed) {
          digitalTwin.setZ(digitalTwin.targetZ - 0.05);
        }
      }
    } else {
      if (gamepadPill) gamepadPill.style.display = "none";
    }

    requestAnimationFrame(pollGamepad);
  }
  requestAnimationFrame(pollGamepad);

  // KEYBOARD TELEOP CONTROLLER (W/A/S/D/Q/E/Space)
  const pressedKeys = new Set();
  let keyTeleopInterval = null;

  function updateKeyboardTeleop() {
    const mult = window.speedMultiplier || 1.0;
    const baseLin = 0.28 * mult;
    const baseAng = 0.45 * mult;

    let vx = 0.0;
    let vy = 0.0;
    let wz = 0.0;

    if (pressedKeys.has("KeyW") || pressedKeys.has("ArrowUp")) vx += baseLin;
    if (pressedKeys.has("KeyS") || pressedKeys.has("ArrowDown")) vx -= baseLin;
    if (pressedKeys.has("KeyA") || pressedKeys.has("ArrowLeft")) vy += baseLin;
    if (pressedKeys.has("KeyD") || pressedKeys.has("ArrowRight")) vy -= baseLin;
    if (pressedKeys.has("KeyQ")) wz += baseAng;
    if (pressedKeys.has("KeyE")) wz -= baseAng;

    if (pressedKeys.has("Space")) {
      vx = 0.0;
      vy = 0.0;
      wz = 0.0;
    }

    fetch("/api/cmd_vel", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        vx: Number(vx.toFixed(3)),
        vy: Number(vy.toFixed(3)),
        wz: Number(wz.toFixed(3)),
      }),
    }).catch(() => {});
  }

  window.addEventListener("keydown", (e) => {
    // Ignore when typing inside input or textarea
    if (["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName)) return;
    const targetCodes = ["KeyW", "KeyS", "KeyA", "KeyD", "KeyQ", "KeyE", "Space", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"];
    if (targetCodes.includes(e.code)) {
      e.preventDefault();
      if (!pressedKeys.has(e.code)) {
        pressedKeys.add(e.code);
        updateKeyboardTeleop();
        if (!keyTeleopInterval) {
          keyTeleopInterval = setInterval(updateKeyboardTeleop, 100);
        }
      }
    }
  });

  window.addEventListener("keyup", (e) => {
    if (["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName)) return;
    if (pressedKeys.has(e.code)) {
      pressedKeys.delete(e.code);
      if (pressedKeys.size === 0) {
        clearInterval(keyTeleopInterval);
        keyTeleopInterval = null;
        fetch("/api/cmd_vel", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ vx: 0.0, vy: 0.0, wz: 0.0 }),
        }).catch(() => {});
      } else {
        updateKeyboardTeleop();
      }
    }
  });

  // 2. Tab Navigation
  const tabButtons = document.querySelectorAll(".tab-btn");
  const tabPanels = document.querySelectorAll(".view-panel");

  tabButtons.forEach((btn) => {
    btn.addEventListener("click", () => {
      tabButtons.forEach((b) => b.classList.remove("active"));
      tabPanels.forEach((p) => p.classList.remove("active"));

      btn.classList.add("active");
      const targetId = btn.dataset.target;
      const targetPanel = document.getElementById(targetId);
      if (targetPanel) {
        targetPanel.classList.add("active");
        if (targetId === "viewOperation") {
          setTimeout(() => {
            canvasMap.resize();
            digitalTwin.resize();
          }, 50);
        } else if (targetId === "viewWarehouse") {
          loadWarehouseData();
        } else if (targetId === "viewReports") {
          loadReportsSummary();
        }
      }
    });
  });

  // 3. Toast Notification Utility
  window.showToast = function (msg, isError = false) {
    const toast = document.getElementById("scadaToast");
    if (!toast) return;
    toast.innerText = msg;
    toast.style.background = isError ? "rgba(239, 68, 68, 0.95)" : "rgba(16, 185, 129, 0.95)";
    toast.style.display = "block";
    toast.style.opacity = "1";
    setTimeout(() => {
      toast.style.opacity = "0";
      setTimeout(() => (toast.style.display = "none"), 300);
    }, 2800);
  };

  // 4. WebSocket Telemetry Stream (10Hz)
  let ws = null;
  function connectWebSocket() {
    const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
    const wsUrl = `${protocol}//${window.location.host}/ws/telemetry`;
    ws = new WebSocket(wsUrl);

    let httpFallbackTimer = null;
    function startHttpFallback() {
      if (httpFallbackTimer) return;
      httpFallbackTimer = setInterval(() => {
        if (ws && ws.readyState === WebSocket.OPEN) {
          clearInterval(httpFallbackTimer);
          httpFallbackTimer = null;
          return;
        }
        fetch("/api/status")
          .then((r) => r.json())
          .then((data) => {
            if (data && data.telemetry) {
              updateTelemetryUI(data.telemetry);
              const ind = document.getElementById("wsStatusIndicator");
              const txt = document.getElementById("wsStatusText");
              if (ind) ind.style.background = "#38bdf8";
              if (txt) txt.innerText = "HTTP-2HZ";
            }
          })
          .catch(() => {});
      }, 500);
    }

    ws.onopen = () => {
      if (httpFallbackTimer) {
        clearInterval(httpFallbackTimer);
        httpFallbackTimer = null;
      }
      document.getElementById("wsStatusIndicator").style.background = "#10b981";
      document.getElementById("wsStatusText").innerText = "ONLINE";
    };

    ws.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);
        updateTelemetryUI(data);
      } catch (err) {
        console.error("WS Parse error:", err);
      }
    };

    ws.onclose = () => {
      startHttpFallback();
      document.getElementById("wsStatusIndicator").style.background = "#ef4444";
      document.getElementById("wsStatusText").innerText = "OFFLINE";
      setTimeout(connectWebSocket, 2000);
    };

    ws.onerror = () => {
      startHttpFallback();
      ws.close();
    };
  }
  connectWebSocket();

  function updateTelemetryUI(data) {
    // Kinematics
    document.getElementById("vxVal").innerText = data.vx.toFixed(2);
    document.getElementById("vyVal").innerText = data.vy.toFixed(2);
    document.getElementById("wzVal").innerText = data.wz.toFixed(2);

    // RPM 4 Wheels
    if (data.rpm) {
      document.getElementById("rpmFL").innerText = data.rpm.fl.toFixed(0);
      document.getElementById("rpmFR").innerText = data.rpm.fr.toFixed(0);
      document.getElementById("rpmRL").innerText = data.rpm.rl.toFixed(0);
      document.getElementById("rpmRR").innerText = data.rpm.rr.toFixed(0);
    }

    // Battery
    const vbat = data.battery_voltage;
    const vbatEl = document.getElementById("vbatVal");
    vbatEl.innerText = `${vbat.toFixed(1)}V`;
    if (vbat < 10.8) {
      vbatEl.style.color = "#ef4444";
      document.getElementById("lowBatWarning").style.display = "flex";
    } else if (vbat < 11.4) {
      vbatEl.style.color = "#f59e0b";
      document.getElementById("lowBatWarning").style.display = "none";
    } else {
      vbatEl.style.color = "#10b981";
      document.getElementById("lowBatWarning").style.display = "none";
    }

    // IMU Yaw & LiDAR
    document.getElementById("imuYawVal").innerText = `${data.imu_yaw.toFixed(1)}°`;
    document.getElementById("lidarDistVal").innerText = `${data.lidar_min_dist.toFixed(2)}m`;
    document.getElementById("navStatusVal").innerText = data.nav2_status;

    // Floor Profile
    if (data.floor_profile) {
      document.getElementById("topFloorProfile").innerText = data.floor_profile;
    }

    // E-Stop Banner
    const estopBanner = document.getElementById("estopBanner");
    if (data.is_estop) {
      estopBanner.style.display = "flex";
    } else {
      estopBanner.style.display = "none";
    }

    // Update Map
    canvasMap.updateRobotPose(data.x, data.y, data.yaw);
    if (data.lidar_points) {
      canvasMap.updateLidarPoints(data.lidar_points);
    }

    // Sync Digital Twin XYZ
    if (data.lift_z !== undefined && typeof digitalTwin !== "undefined" && digitalTwin) {
      digitalTwin.setZ(data.lift_z);
    }
    if (data.is_clamped !== undefined && typeof digitalTwin !== "undefined" && digitalTwin && digitalTwin.isClamped !== data.is_clamped) {
      digitalTwin.isClamped = data.is_clamped;
    }
  }

  // 5. Emergency Stop Actions
  document.getElementById("btnEstop").addEventListener("click", () => {
    fetch("/api/emergency_stop", { method: "POST" })
      .then((r) => r.json())
      .then(() => showToast("🛑 ĐÃ DỪNG KHẨN CẤP (E-STOP)", true));
  });

  document.getElementById("btnResetEstop")?.addEventListener("click", () => {
    fetch("/api/reset_estop", { method: "POST" })
      .then((r) => r.json())
      .then(() => showToast("Đã khôi phục sau E-Stop"));
  });

  // Mobile quick dock
  document.getElementById("quickDockBtn")?.addEventListener("click", () => {
    fetch("/api/nav/dock", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ dock_pose: [0.5, 0.5, 0.0] }),
    }).then(() => showToast("⚡ Đang tự động chạy về Trạm Sạc..."));
  });

  // Mobile quick inbound station
  document.getElementById("btnQuickInboundStation")?.addEventListener("click", () => {
    const station = window.canvasMap?.stations?.inbound_station || [1.2, 1.2, 0.0];
    fetch("/api/nav/goal", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ x: station[0], y: station[1], yaw: station[2] || 0.0 }),
    })
      .then((r) => r.json())
      .then(() => {
        if (window.canvasMap) {
          window.canvasMap.navGoal = { x: station[0], y: station[1] };
        }
        showToast("📥 Đang điều hướng AGV tới Trạm Nhập...");
      })
      .catch((err) => showToast(`Lỗi: ${err}`, true));
  });

  // 6. Racks & Warehouse Management (CLO2 WMS)
  let cachedRacks = [];
  let cachedOrders = [];

  function loadWarehouseData() {
    loadRacks();
    loadWarehouseOrders();
  }

  function loadRacks() {
    fetch("/api/warehouse/racks")
      .then((r) => r.json())
      .then((racks) => {
        cachedRacks = racks || [];
        canvasMap.updateRacks(cachedRacks);
        renderRacksGrid(cachedRacks);
        renderWarehouseRacksTable(cachedRacks);
      })
      .catch((err) => console.error("Error loading racks:", err));
  }

  function renderRacksGrid(racks) {
    const grid = document.getElementById("racksMatrixGrid");
    if (!grid) return;
    grid.innerHTML = "";
    racks.forEach((rack) => {
      const cell = document.createElement("div");
      cell.className = `rack-cell ${rack.status.toLowerCase()}`;
      cell.innerHTML = `
        <div class="rack-id-label">${rack.rack_id}</div>
        <div class="rack-status-text">${rack.status}</div>
      `;
      cell.addEventListener("click", () => {
        showToast(`Kệ ${rack.rack_id}: ${rack.item_id || "Trống"}`);
      });
      grid.appendChild(cell);
    });
  }

  function renderWarehouseRacksTable(racks) {
    const tbody = document.getElementById("warehouseRacksTableBody");
    if (!tbody) return;
    tbody.innerHTML = "";
    if (!racks || racks.length === 0) {
      tbody.innerHTML = `<tr><td colspan="6" style="text-align: center; color: var(--text-muted); padding: 16px;">Chưa có ô kệ nào trong CSDL. Bấm 'Khôi Phục 4 Kệ Chuẩn' ở Cấu Hình Kho để tạo.</td></tr>`;
      return;
    }

    racks.forEach((rack) => {
      const tr = document.createElement("tr");
      const isOcc = rack.status === "OCCUPIED";
      const statusBadge = isOcc
        ? `<span class="badge-status occupied">ĐÃ CHỨA</span>`
        : `<span class="badge-status empty">TRỐNG</span>`;

      tr.innerHTML = `
        <td style="font-weight: 700; font-family: var(--font-mono); color: var(--accent-cyan);">${rack.rack_id}</td>
        <td>(${rack.x.toFixed(2)}, ${rack.y.toFixed(2)})</td>
        <td>${((rack.yaw || 0) * 180 / Math.PI).toFixed(0)}°</td>
        <td>${statusBadge}</td>
        <td style="font-family: var(--font-mono);">${rack.item_id || "<span style='color:var(--text-muted)'>--</span>"}</td>
        <td style="text-align: right;">
          <button class="scada-btn btn-rack-nav" data-x="${rack.x}" data-y="${rack.y}" data-yaw="${rack.yaw}" data-id="${rack.rack_id}" style="padding: 2px 8px; font-size: 0.70rem;">
            🎯 Tới Kệ
          </button>
        </td>
      `;
      tbody.appendChild(tr);
    });

    tbody.querySelectorAll(".btn-rack-nav").forEach((b) => {
      b.addEventListener("click", () => {
        const x = parseFloat(b.dataset.x);
        const y = parseFloat(b.dataset.y);
        const yaw = parseFloat(b.dataset.yaw);
        const id = b.dataset.id;
        fetch("/api/nav/goal", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ x, y, yaw }),
        }).then(() => {
          if (window.canvasMap) window.canvasMap.navGoal = { x, y };
          showToast(`🎯 Đang điều hướng AGV tới Kệ ${id}...`);
        });
      });
    });
  }

  function loadWarehouseOrders() {
    fetch("/api/warehouse/orders")
      .then((r) => r.json())
      .then((orders) => {
        cachedOrders = orders || [];
        renderWarehouseOrdersTable(cachedOrders);
        updateActiveMissionCard(cachedOrders);
      })
      .catch((err) => console.error("Error loading orders:", err));
  }

  function updateActiveMissionCard(orders) {
    const titleEl = document.getElementById("activeMissionTitle");
    const detailEl = document.getElementById("activeMissionDetail");
    const statusEl = document.getElementById("activeMissionStatus");
    if (!titleEl || !detailEl || !statusEl) return;

    const active = orders.find((o) => o.status === "PENDING" || o.status === "IN_PROGRESS");
    if (active) {
      titleEl.innerText = `${active.order_type} #${active.order_id}`;
      detailEl.innerText = `Vị trí: Kệ ${active.rack_id} | Kiện: ${active.item_id}`;
      statusEl.innerText = active.status === "IN_PROGRESS" ? "ĐANG THỰC HIỆN" : "CHỜ TIẾP NHẬN";
      statusEl.style.color = "var(--accent-amber)";
    } else {
      const last = orders[0];
      if (last) {
        titleEl.innerText = `${last.order_type} #${last.order_id} (${last.status})`;
        detailEl.innerText = `Kệ ${last.rack_id} | Kiện: ${last.item_id}`;
      } else {
        titleEl.innerText = "Chưa có đơn";
        detailEl.innerText = "Vị trí: -- | Pallet: --";
      }
      statusEl.innerText = "SẴN SÀNG NHẬN LỆNH";
      statusEl.style.color = "var(--accent-green)";
    }
  }

  function renderWarehouseOrdersTable(orders) {
    const tbody = document.getElementById("warehouseOrdersTableBody");
    if (!tbody) return;
    tbody.innerHTML = "";
    if (!orders || orders.length === 0) {
      tbody.innerHTML = `<tr><td colspan="7" style="text-align: center; color: var(--text-muted); padding: 16px;">Chưa có đơn hàng nào trong CSDL. Bấm '➕ Tạo Lệnh Xuất/Nhập' để thêm.</td></tr>`;
      return;
    }

    orders.forEach((o) => {
      const tr = document.createElement("tr");
      const typeBadge = o.order_type === "INBOUND"
        ? `<span class="badge-status" style="background:rgba(56,189,248,0.15); color:#38bdf8; border:1px solid #38bdf8;">NHẬP KHO</span>`
        : `<span class="badge-status" style="background:rgba(192,132,252,0.15); color:#c084fc; border:1px solid #c084fc;">XUẤT KHO</span>`;

      const stClass = o.status.toLowerCase();
      const statusBadge = `<span class="badge-status ${stClass}">${o.status}</span>`;

      let actionHtml = `<span style="color:var(--text-muted); font-size:0.72rem;">Đã đóng</span>`;
      if (o.status === "PENDING" || o.status === "IN_PROGRESS") {
        actionHtml = `
          <button class="scada-btn scada-btn-success btn-order-complete" data-id="${o.order_id}" style="padding: 2px 6px; font-size: 0.68rem;">✅ Xong</button>
          <button class="scada-btn scada-btn-danger btn-order-cancel" data-id="${o.order_id}" style="padding: 2px 6px; font-size: 0.68rem;">❌ Hủy</button>
        `;
      }

      tr.innerHTML = `
        <td style="font-weight:700; font-family:var(--font-mono);">#${o.order_id}</td>
        <td>${typeBadge}</td>
        <td style="font-weight:700; color:var(--accent-cyan); font-family:var(--font-mono);">${o.rack_id}</td>
        <td style="font-family:var(--font-mono);">${o.item_id}</td>
        <td>${statusBadge}</td>
        <td style="font-size:0.72rem; color:var(--text-dim);">${o.created_at || "--"}</td>
        <td style="text-align: right;">${actionHtml}</td>
      `;
      tbody.appendChild(tr);
    });

    tbody.querySelectorAll(".btn-order-complete").forEach((b) => {
      b.addEventListener("click", () => {
        const id = parseInt(b.dataset.id);
        fetch("/api/warehouse/order/status", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ order_id: id, status: "COMPLETED" }),
        })
          .then((r) => r.json())
          .then(() => {
            showToast(`✅ Đã hoàn tất đơn hàng #${id}`);
            loadWarehouseData();
          });
      });
    });

    tbody.querySelectorAll(".btn-order-cancel").forEach((b) => {
      b.addEventListener("click", () => {
        const id = parseInt(b.dataset.id);
        fetch("/api/warehouse/order/status", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ order_id: id, status: "CANCELLED" }),
        })
          .then((r) => r.json())
          .then(() => {
            showToast(`❌ Đã hủy đơn hàng #${id}`);
            loadWarehouseData();
          });
      });
    });
  }

  // Filter & Search Warehouse tables
  const inputSearch = document.getElementById("inputSearchWarehouse");
  const btnSearch = document.getElementById("btnSearchWarehouse");
  const btnResetSearch = document.getElementById("btnResetSearchWarehouse");

  function filterWarehouseTables(query) {
    const q = (query || "").trim().toLowerCase();
    if (!q) {
      renderWarehouseRacksTable(cachedRacks);
      renderWarehouseOrdersTable(cachedOrders);
      return;
    }

    const filteredRacks = cachedRacks.filter(
      (r) =>
        r.rack_id.toLowerCase().includes(q) ||
        (r.item_id && r.item_id.toLowerCase().includes(q)) ||
        r.status.toLowerCase().includes(q)
    );
    renderWarehouseRacksTable(filteredRacks);

    const filteredOrders = cachedOrders.filter(
      (o) =>
        String(o.order_id).includes(q) ||
        o.rack_id.toLowerCase().includes(q) ||
        o.item_id.toLowerCase().includes(q) ||
        o.order_type.toLowerCase().includes(q) ||
        o.status.toLowerCase().includes(q)
    );
    renderWarehouseOrdersTable(filteredOrders);
  }

  btnSearch?.addEventListener("click", () => {
    filterWarehouseTables(inputSearch ? inputSearch.value : "");
  });
  inputSearch?.addEventListener("input", (e) => {
    filterWarehouseTables(e.target.value);
  });
  btnResetSearch?.addEventListener("click", () => {
    if (inputSearch) inputSearch.value = "";
    filterWarehouseTables("");
  });

  document.getElementById("btnRefreshRacksTable")?.addEventListener("click", () => {
    loadRacks();
    showToast("🔄 Đã cập nhật danh sách ô kệ");
  });
  document.getElementById("btnRefreshOrders")?.addEventListener("click", () => {
    loadWarehouseOrders();
    showToast("🔄 Đã cập nhật danh sách đơn hàng");
  });

  // Modal manual order creation
  const modalCreateOrder = document.getElementById("modalCreateOrder");
  const btnCreateOrderManual = document.getElementById("btnCreateOrderManual");
  const btnCloseModalOrder = document.getElementById("btnCloseModalOrder");
  const btnCancelModalOrder = document.getElementById("btnCancelModalOrder");
  const btnSubmitModalOrder = document.getElementById("btnSubmitModalOrder");

  btnCreateOrderManual?.addEventListener("click", () => {
    const itemIdInput = document.getElementById("modalOrderItemId");
    if (itemIdInput && !itemIdInput.value) {
      itemIdInput.value = `PALLET_${Math.floor(100 + Math.random() * 900)}`;
    }
    if (modalCreateOrder) modalCreateOrder.style.display = "flex";
  });

  function closeModalOrder() {
    if (modalCreateOrder) modalCreateOrder.style.display = "none";
  }

  btnCloseModalOrder?.addEventListener("click", closeModalOrder);
  btnCancelModalOrder?.addEventListener("click", closeModalOrder);

  btnSubmitModalOrder?.addEventListener("click", () => {
    const orderType = document.getElementById("modalOrderType")?.value || "INBOUND";
    const rackId = document.getElementById("modalOrderRack")?.value || null;
    const itemId = document.getElementById("modalOrderItemId")?.value.trim() || `PALLET_${Math.floor(100 + Math.random() * 900)}`;

    fetch("/api/warehouse/order", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ order_type: orderType, rack_id: rackId || null, item_id: itemId }),
    })
      .then((r) => r.json())
      .then((res) => {
        if (res.success) {
          showToast(`🚀 Tạo lệnh #${res.order_id} thành công! Kệ: ${res.rack_id}`);
          closeModalOrder();
          loadWarehouseData();
        } else {
          showToast(`Lỗi tạo lệnh: ${res.detail || "Thất bại"}`, true);
        }
      })
      .catch((err) => showToast(`Lỗi: ${err}`, true));
  });

  // Optimize Inbound Button (Tab 1)
  document.getElementById("btnAutoInbound")?.addEventListener("click", () => {
    const itemId = `PALLET_${Math.floor(100 + Math.random() * 900)}`;
    fetch("/api/warehouse/order", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ order_type: "INBOUND", item_id: itemId }),
    })
      .then((r) => r.json())
      .then((res) => {
        if (res.success) {
          showToast(`📦 Tự động gán ô tối ưu: ${res.rack_id} cho kiện ${res.item_id}`);
          loadWarehouseData();
        } else {
          showToast("Lỗi gán ô: " + (res.detail || "Không khả dụng"), true);
        }
      });
  });

  // Digital Twin Controls & Backend Actuator Sync
  function syncActuator(liftZ, isClamped) {
    fetch("/api/robot/actuator", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ lift_z: liftZ, is_clamped: isClamped }),
    }).catch(() => {});
  }

  document.getElementById("btnTwinLiftUp")?.addEventListener("click", () => {
    if (typeof digitalTwin !== "undefined" && digitalTwin) {
      digitalTwin.setZ(0.9);
      syncActuator(0.9, null);
      showToast("▲ Nâng càng Digital Twin (90%)");
    }
  });
  document.getElementById("btnTwinLiftDown")?.addEventListener("click", () => {
    if (typeof digitalTwin !== "undefined" && digitalTwin) {
      digitalTwin.setZ(0.1);
      syncActuator(0.1, null);
      showToast("▼ Hạ càng Digital Twin (10%)");
    }
  });
  document.getElementById("btnTwinClamp")?.addEventListener("click", () => {
    if (typeof digitalTwin !== "undefined" && digitalTwin) {
      digitalTwin.toggleClamp();
      syncActuator(null, digitalTwin.isClamped);
      showToast(`🔒 ${digitalTwin.isClamped ? "Đã Khóa Kẹp Càng" : "Đã Mở Kẹp Càng"}`);
    }
  });

  // 7. Commissioning & Real ROS 2 Map Management
  function loadAvailableMaps() {
    fetch("/api/maps")
      .then((r) => r.json())
      .then((data) => {
        const maps = data.maps || [];
        const selQuick = document.getElementById("selectWarehouseProfile");
        const selMap = document.getElementById("selectMapProfile");

        if (selQuick) selQuick.innerHTML = "";
        if (selMap) selMap.innerHTML = "";

        maps.forEach((m) => {
          const opt1 = document.createElement("option");
          opt1.value = m.id;
          opt1.innerText = `${m.name} (${(m.width * m.resolution).toFixed(1)}m × ${(m.height * m.resolution).toFixed(1)}m)`;
          if (m.is_active) opt1.selected = true;
          if (selQuick) selQuick.appendChild(opt1);

          const opt2 = document.createElement("option");
          opt2.value = m.id;
          opt2.innerText = `${m.name} [${m.id}.yaml]`;
          if (m.is_active) opt2.selected = true;
          if (selMap) selMap.appendChild(opt2);
        });

        // Update preview
        updateMapPreview(selMap ? selMap.value : maps[0]?.id);
      })
      .catch((err) => console.warn("Lỗi tải danh sách map:", err));
  }

  function updateMapPreview(mapId) {
    if (!mapId) return;
    const img = document.getElementById("mapPreviewImg");
    const metaEl = document.getElementById("mapPreviewMeta");
    if (img) img.src = `/api/map/image?id=${mapId}&t=${Date.now()}`;
    if (metaEl) metaEl.innerText = `Bản đồ: ${mapId}.yaml (Kích thước: 0.05m/pixel)`;
  }

  const selectMapProfile = document.getElementById("selectMapProfile");
  if (selectMapProfile) {
    selectMapProfile.addEventListener("change", (e) => {
      updateMapPreview(e.target.value);
    });
  }

  // Nạp map từ Module 2
  document.getElementById("btnLoadMapToCanvas")?.addEventListener("click", () => {
    const mapId = selectMapProfile ? selectMapProfile.value : "phong_lam_viec";
    fetch("/api/map/select", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ map_id: mapId }),
    })
      .then((r) => r.json())
      .then((res) => {
        if (res.success) {
          canvasMap.loadActiveMap();
          showToast(`🗺️ Đã nạp bản đồ [${mapId}] lên SCADA thành công!`);
          // Chuyển sang tab Vận Hành
          document.querySelector('.tab-btn[data-target="viewOperation"]')?.click();
        } else {
          showToast("Lỗi nạp map!", true);
        }
      });
  });

  // 1-Click Load nhanh trên thanh top
  document.getElementById("btnQuickLoadProfile")?.addEventListener("click", () => {
    const sel = document.getElementById("selectWarehouseProfile");
    const mapId = sel ? sel.value : "phong_lam_viec";
    fetch("/api/map/select", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ map_id: mapId }),
    })
      .then((r) => r.json())
      .then((res) => {
        if (res.success) {
          canvasMap.loadActiveMap();
          showToast(`⚡ Đã nạp bản đồ & cấu hình kho [${mapId}] thành công trong 1 giây!`);
          document.querySelector('.tab-btn[data-target="viewOperation"]')?.click();
        }
      });
  });

  // Khởi động Nav2 với map đã chọn
  document.getElementById("btnLaunchNav2WithMap")?.addEventListener("click", () => {
    const btn = document.getElementById("btnLaunchNav2WithMap");
    runDebouncedAction(btn, "⏳ Đang chạy Nav2...", () => {
      const mapId = selectMapProfile ? selectMapProfile.value : "phong_lam_viec";
      return fetch("/api/supervisor/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          service_name: "agv_nav2",
          params: { map: mapId },
        }),
      })
        .then((r) => r.json())
        .then(() => {
          showToast(`🚀 Đang khởi động Nav2 Stack với bản đồ [${mapId}.yaml]...`);
          updateTmuxLogs();
        });
    });
  });

  // Bật SLAM Toolbox
  document.getElementById("btnStartSlamToolbox")?.addEventListener("click", () => {
    const btn = document.getElementById("btnStartSlamToolbox");
    runDebouncedAction(btn, "⏳ Đang bật SLAM...", () => {
      canvasMap.toggleLiveMapping(true);
      document.querySelector('.tab-btn[data-target="viewOperation"]')?.click();
      return fetch("/api/supervisor/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ service_name: "agv_slam" }),
      })
        .then((r) => r.json())
        .then(() => {
          showToast("📡 Đã khởi chạy SLAM Toolbox! Live SLAM Map & Laser RPLIDAR C1 đang hiển thị.");
          updateTmuxLogs();
        });
    });
  });

  // Quy trình Lưu Bản Đồ SLAM Mới
  const btnSaveNewMap = document.getElementById("btnSaveNewMap");
  const inputNewMapName = document.getElementById("inputNewMapName");
  const saveMapStatusBadge = document.getElementById("saveMapStatusBadge");

  btnSaveNewMap?.addEventListener("click", () => {
    const rawName = inputNewMapName ? inputNewMapName.value.trim() : "";
    const mapName = rawName || `map_${Date.now()}`;

    if (saveMapStatusBadge) {
      saveMapStatusBadge.innerText = "ĐANG LƯU...";
      saveMapStatusBadge.style.color = "#f59e0b";
    }

    runDebouncedAction(btnSaveNewMap, "⏳ Đang lưu map...", () => {
      return fetch("/api/map/save", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ map_name: mapName }),
      })
        .then((r) => r.json())
        .then((res) => {
          if (res && res.success) {
            showToast(`💾 Đã lưu thành công bản đồ SLAM: [${res.map_name}]!`);
            if (saveMapStatusBadge) {
              saveMapStatusBadge.innerText = "THÀNH CÔNG";
              saveMapStatusBadge.style.color = "#10b981";
            }
            // Auto reload maps and load onto canvas
            loadAvailableMaps();
            setTimeout(() => {
              const selMap = document.getElementById("selectMapProfile");
              if (selMap) {
                selMap.value = res.map_name;
              }
              canvasMap.loadActiveMap();
            }, 800);
          } else {
            showToast(`Lỗi lưu bản đồ: ${res?.message || "Thất bại"}`, true);
            if (saveMapStatusBadge) {
              saveMapStatusBadge.innerText = "LỖI";
              saveMapStatusBadge.style.color = "#ef4444";
            }
          }
        })
        .catch((err) => {
          showToast(`Lỗi mạng/lưu: ${err}`, true);
          if (saveMapStatusBadge) {
            saveMapStatusBadge.innerText = "LỖI";
            saveMapStatusBadge.style.color = "#ef4444";
          }
        });
    });
  });

  // Áp dụng Profile sàn
  document.getElementById("btnApplyFloor")?.addEventListener("click", () => {
    const selFloor = document.getElementById("selectFloorProfile");
    const profile = selFloor ? selFloor.value : "san_gym";
    fetch("/api/floor_profile", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ profile }),
    })
      .then((r) => r.json())
      .then((res) => {
        document.getElementById("topFloorProfile").innerText = res.floor_profile;
        showToast(`📐 Đã áp dụng Profile mặt sàn: ${res.floor_profile}`);
      })
      .catch((err) => showToast(`Lỗi áp dụng sàn: ${err}`, true));
  });

  // Đặt lại kệ chuẩn
  document.getElementById("btnResetAllRacks")?.addEventListener("click", () => {
    fetch("/api/warehouse/racks/reset_standard", { method: "POST" })
      .then((r) => r.json())
      .then(() => {
        loadWarehouseData();
        showToast("📍 Đã khôi phục 4 ô kệ chuẩn A1, A2, B1, B2");
      })
      .catch((err) => showToast(`Lỗi khôi phục kệ: ${err}`, true));
  });

  // Lấy vị trí xe hiện tại làm Dock
  document.getElementById("btnSetDockCurrentPose")?.addEventListener("click", () => {
    if (window.canvasMap && window.canvasMap.robotPose) {
      const p = window.canvasMap.robotPose;
      window.canvasMap.stations.charging_dock = [p.x, p.y, p.yaw];
      fetch("/api/warehouse/configs/save", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          name: "current_runtime_config",
          map_path: "/maps/phong_lam_viec.yaml",
          floor_profile: document.getElementById("topFloorProfile")?.innerText || "san_gym",
          stations: window.canvasMap.stations,
        }),
      }).catch(() => {});
      showToast(`⚡ Đã lưu vị trí xe (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) làm Trạm Sạc!`);
    }
  });

  // 8. TMUX Background Stacks & Real-time Logs Console
  function updateTmuxLogs() {
    const selSession = document.getElementById("selectTmuxSession");
    const sessionVal = selSession && selSession.value !== "auto" ? selSession.value : "";
    const url = sessionVal ? `/api/tmux/logs?session=${sessionVal}&lines=60` : `/api/tmux/logs?lines=60`;

    fetch(url)
      .then((r) => r.json())
      .then((data) => {
        const term = document.getElementById("tmuxTerminalOutput");
        const badge = document.getElementById("tmuxActiveSessionBadge");
        if (term && data.logs) {
          term.textContent = data.logs;
          term.scrollTop = term.scrollHeight;
        }
        if (badge) {
          if (data.session) {
            badge.innerText = `SESSION: ${data.session}`;
            badge.style.color = "#10b981";
            badge.style.borderColor = "#10b981";
            badge.style.background = "rgba(16, 185, 129, 0.2)";
          } else {
            badge.innerText = "CHƯA CÓ STACK CHẠY";
            badge.style.color = "var(--text-muted)";
            badge.style.borderColor = "var(--border-color)";
            badge.style.background = "rgba(255, 255, 255, 0.05)";
          }
        }
      })
      .catch(() => {});
  }

  // Refresh button
  document.getElementById("btnRefreshTmuxLogs")?.addEventListener("click", () => {
    updateTmuxLogs();
    showToast("🔄 Đã cập nhật Terminal Log!");
  });

  // Switch session dropdown
  document.getElementById("selectTmuxSession")?.addEventListener("change", () => {
    updateTmuxLogs();
  });

  // Auto-polling tmux logs every 3s
  setInterval(() => {
    const commPanel = document.getElementById("viewCommissioning");
    if (commPanel && commPanel.classList.contains("active")) {
      updateTmuxLogs();
    }
  }, 3000);

  // DEBOUNCE & BUTTON STATE FEEDBACK HELPER
  function runDebouncedAction(btn, loadingText, actionFn) {
    if (!btn || btn.disabled) return;
    const originalText = btn.innerHTML;
    btn.disabled = true;
    btn.innerHTML = loadingText;

    let restored = false;
    const restore = () => {
      if (restored) return;
      restored = true;
      btn.disabled = false;
      btn.innerHTML = originalText;
    };

    const safetyTimer = setTimeout(restore, 2500);

    try {
      const res = actionFn();
      if (res && typeof res.then === "function") {
        res.finally(() => {
          clearTimeout(safetyTimer);
          restore();
        });
      } else {
        setTimeout(() => {
          clearTimeout(safetyTimer);
          restore();
        }, 1200);
      }
    } catch (err) {
      clearTimeout(safetyTimer);
      restore();
    }
  }

  // Bật chế độ Lái Thủ Công & Gamepad (Base driver + Teleop Gamepad)
  document.getElementById("btnStartManualTeleop")?.addEventListener("click", () => {
    const btn = document.getElementById("btnStartManualTeleop");
    runDebouncedAction(btn, "⏳ Đang thực thi...", () => {
      showToast("🚀 Đang khởi chạy Base Driver + Gamepad trong tmux 'agv_teleop'...");
      return fetch("/api/supervisor/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ service_name: "agv_teleop" }),
      })
        .then((r) => r.json())
        .then((res) => {
          if (res.success) {
            showToast("🕹️ Đã bật Driver Base & Gamepad! Bạn có thể lái xe bằng tay cầm hoặc bàn phím.");
            updateTmuxLogs();
          } else {
            showToast("Lỗi khởi chạy teleop!", true);
          }
        })
        .catch((err) => showToast(`Lỗi: ${err}`, true));
    });
  });

  // Nút Test Tay Lái 4 Bánh (Hardware Drive Verification)
  document.getElementById("btnTestDriveChassis")?.addEventListener("click", () => {
    const btn = document.getElementById("btnTestDriveChassis");
    runDebouncedAction(btn, "⏳ Đang phát xung...", () => {
      showToast("⚡ Đang kích hoạt chu trình TEST TAY LÁI (Tiến -> Lùi -> Dạt -> Xoay)...");
      return fetch("/api/teleop/test_drive", { method: "POST" })
        .then((r) => r.json())
        .then((res) => {
          if (res.success) {
            showToast("✅ Đang phát xung kiểm tra tay lái 4 bánh Mecanum!");
          } else {
            showToast(res.detail || "Không thể chạy test!", true);
          }
        })
        .catch((err) => showToast(`Lỗi test: ${err}`, true));
    });
  });

  // Nút Dừng Toàn Bộ Stack ROS 2
  function stopAllRosStacks() {
    const btnStop1 = document.getElementById("btnStopRosStackOp");
    const btnStop2 = document.getElementById("btnStopTmuxStack");
    [btnStop1, btnStop2].forEach((btn) => {
      if (btn) {
        btn.disabled = true;
        btn.innerHTML = "⏳ Đang dừng...";
      }
    });

    fetch("/api/supervisor/stop", { method: "POST" })
      .then((r) => r.json())
      .then(() => {
        showToast("🛑 Đã dừng toàn bộ tiến trình ROS 2 trong tmux!");
        updateTmuxLogs();
      })
      .finally(() => {
        setTimeout(() => {
          if (btnStop1) {
            btnStop1.disabled = false;
            btnStop1.innerHTML = "🛑 Dừng Toàn Bộ Stack ROS 2";
          }
          if (btnStop2) {
            btnStop2.disabled = false;
            btnStop2.innerHTML = "🛑 Dừng Stack";
          }
        }, 1200);
      });
  }
  document.getElementById("btnStopRosStackOp")?.addEventListener("click", stopAllRosStacks);
  document.getElementById("btnStopTmuxStack")?.addEventListener("click", stopAllRosStacks);

  // Supervisor Live Session Monitoring (every 2s)
  function pollSupervisorStatus() {
    fetch("/api/supervisor/status")
      .then((r) => r.json())
      .then((data) => {
        const sessions = data.sessions || [];
        const btnTeleop = document.getElementById("btnStartManualTeleop");
        const btnSlam = document.getElementById("btnStartSlamToolbox");
        const btnSlamQuick = document.getElementById("btnLaunchSlamQuick");
        const btnNav2 = document.getElementById("btnLaunchNav2WithMap");
        const btnNav2Quick = document.getElementById("btnLaunchNav2Quick");
        const btnCalib = document.getElementById("btnRunAutoFloorCalib");
        const btnEkf = document.getElementById("btnRunNetworkEkfTune");

        // Teleop
        if (btnTeleop && !btnTeleop.disabled) {
          if (sessions.includes("agv_teleop")) {
            btnTeleop.style.borderColor = "#10b981";
            btnTeleop.style.boxShadow = "0 0 10px rgba(16, 185, 129, 0.4)";
            btnTeleop.innerHTML = "agv_teleop đang chạy - Bấm để dừng/reset";
          } else {
            btnTeleop.style.borderColor = "";
            btnTeleop.style.boxShadow = "";
            btnTeleop.innerHTML = "🕹️ Bật Driver Base + Gamepad";
          }
        }

        // SLAM
        const isSlamRunning = sessions.includes("agv_slam") || sessions.includes("agv_mapping");
        if (isSlamRunning && !canvasMap.isLiveMapping) {
          canvasMap.toggleLiveMapping(true);
        }
        if (btnSlam && !btnSlam.disabled) {
          if (isSlamRunning) {
            btnSlam.style.borderColor = "#10b981";
            btnSlam.style.boxShadow = "0 0 10px rgba(16, 185, 129, 0.4)";
            btnSlam.innerHTML = "agv_mapping đang chạy - Bấm để dừng/reset";
          } else {
            btnSlam.style.borderColor = "";
            btnSlam.style.boxShadow = "";
            btnSlam.innerHTML = "📡 Bật SLAM Quét Bản Đồ Mới";
          }
        }
        if (btnSlamQuick && !btnSlamQuick.disabled) {
          if (isSlamRunning) {
            btnSlamQuick.style.borderColor = "#10b981";
            btnSlamQuick.style.color = "#10b981";
            btnSlamQuick.innerHTML = "📡 SLAM đang chạy";
          } else {
            btnSlamQuick.style.borderColor = "#38bdf8";
            btnSlamQuick.style.color = "#38bdf8";
            btnSlamQuick.innerHTML = "📡 Bật SLAM Quét Map";
          }
        }

        // Nav2
        const isNav2Running = sessions.includes("agv_nav2");
        if (btnNav2 && !btnNav2.disabled) {
          if (isNav2Running) {
            btnNav2.style.borderColor = "#10b981";
            btnNav2.style.boxShadow = "0 0 10px rgba(16, 185, 129, 0.4)";
            btnNav2.innerHTML = "agv_nav2 đang chạy - Bấm để dừng/reset";
          } else {
            btnNav2.style.borderColor = "";
            btnNav2.style.boxShadow = "";
            btnNav2.innerHTML = "⚡ Chạy Nav2 Map Này";
          }
        }
        if (btnNav2Quick && !btnNav2Quick.disabled) {
          if (isNav2Running) {
            btnNav2Quick.style.borderColor = "#10b981";
            btnNav2Quick.style.color = "#10b981";
            btnNav2Quick.innerHTML = "🚀 Nav2 đang chạy";
          } else {
            btnNav2Quick.style.borderColor = "var(--accent-purple)";
            btnNav2Quick.style.color = "#c084fc";
            btnNav2Quick.innerHTML = "🚀 Chạy Nav2 Tự Hành";
          }
        }

        // Calib
        if (btnCalib && !btnCalib.disabled) {
          if (sessions.includes("agv_calib")) {
            btnCalib.style.borderColor = "#10b981";
            btnCalib.style.boxShadow = "0 0 10px rgba(16, 185, 129, 0.4)";
            btnCalib.innerHTML = "⏳ agv_calib đang chạy...";
          } else {
            btnCalib.style.borderColor = "";
            btnCalib.style.boxShadow = "";
            btnCalib.innerHTML = "📐 Auto Calib Sàn";
          }
        }

        // EKF Tune
        if (btnEkf && !btnEkf.disabled) {
          if (sessions.includes("agv_ekf_tune")) {
            btnEkf.style.borderColor = "#10b981";
            btnEkf.style.boxShadow = "0 0 10px rgba(16, 185, 129, 0.4)";
            btnEkf.innerHTML = "⏳ agv_ekf_tune đang đo...";
          } else {
            btnEkf.style.borderColor = "var(--accent-cyan)";
            btnEkf.style.boxShadow = "";
            btnEkf.innerHTML = "📶 Calib Mạng & EKF (tune_network_ekf)";
          }
        }
      })
      .catch(() => {});
  }
  setInterval(pollSupervisorStatus, 2000);

  // Canvas Map Toolbar Button Listeners
  const btnToolPoseEstimate = document.getElementById("btnToolPoseEstimate");
  const btnToolNavGoal = document.getElementById("btnToolNavGoal");
  const btnRotateMapLeft = document.getElementById("btnRotateMapLeft");
  const btnRotateMapRight = document.getElementById("btnRotateMapRight");
  const btnResetMapRotation = document.getElementById("btnResetMapRotation");
  const btnToggleLiveMap = document.getElementById("btnToggleLiveMap");
  const btnFitMap = document.getElementById("btnFitMap");

  function updateToolUI(tool) {
    if (btnToolPoseEstimate) {
      if (tool === "pose_estimate") {
        btnToolPoseEstimate.classList.add("scada-btn-success");
        btnToolPoseEstimate.style.color = "#fff";
      } else {
        btnToolPoseEstimate.classList.remove("scada-btn-success");
        btnToolPoseEstimate.style.color = "#f59e0b";
      }
    }
    if (btnToolNavGoal) {
      if (tool === "navigate") {
        btnToolNavGoal.classList.add("scada-btn-success");
      } else {
        btnToolNavGoal.classList.remove("scada-btn-success");
      }
    }
  }

  btnToolPoseEstimate?.addEventListener("click", () => {
    canvasMap.setTool("pose_estimate");
    updateToolUI("pose_estimate");
  });

  btnToolNavGoal?.addEventListener("click", () => {
    canvasMap.setTool("navigate");
    updateToolUI("navigate");
  });

  btnRotateMapLeft?.addEventListener("click", () => {
    canvasMap.rotateLeft();
    showToast("↺ Đã xoay bản đồ -90°");
  });

  btnRotateMapRight?.addEventListener("click", () => {
    canvasMap.rotateRight();
    showToast("↻ Đã xoay bản đồ +90°");
  });

  btnResetMapRotation?.addEventListener("click", () => {
    canvasMap.resetRotation();
    showToast("🎯 Đã khôi phục góc xoay bản đồ về 0°");
  });

  btnToggleLiveMap?.addEventListener("click", () => {
    const isLive = canvasMap.toggleLiveMapping();
    if (isLive) {
      btnToggleLiveMap.classList.add("scada-btn-success");
      btnToggleLiveMap.style.borderColor = "#ef4444";
      btnToggleLiveMap.innerHTML = "🔴 Live SLAM (BẬT)";
    } else {
      btnToggleLiveMap.classList.remove("scada-btn-success");
      btnToggleLiveMap.style.borderColor = "";
      btnToggleLiveMap.innerHTML = "📡 Live SLAM";
    }
  });

  btnFitMap?.addEventListener("click", () => {
    canvasMap.centerOnMap();
    showToast("🔍 Đã canh chỉnh bản đồ vừa vặn khung hình");
  });

  // Tab click resize map & update tmux logs
  document.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      if (btn.dataset.target === "viewOperation") {
        setTimeout(() => {
          if (window.canvasMap) window.canvasMap.resize();
        }, 100);
      } else if (btn.dataset.target === "viewCommissioning") {
        setTimeout(updateTmuxLogs, 200);
      }
    });
  });

  // Nút Chạy Nav2 Quick & SLAM Quick từ Cột phải Tab Vận Hành
  document.getElementById("btnLaunchNav2Quick")?.addEventListener("click", () => {
    document.getElementById("btnLaunchNav2WithMap")?.click();
  });
  document.getElementById("btnLaunchSlamQuick")?.addEventListener("click", () => {
    document.getElementById("btnStartSlamToolbox")?.click();
  });

  // Chạy Auto Floor Calibrator
  document.getElementById("btnRunAutoFloorCalib")?.addEventListener("click", () => {
    const btn = document.getElementById("btnRunAutoFloorCalib");
    const selFloor = document.getElementById("selectFloorProfile");
    const floorName = selFloor ? selFloor.value : "san_moi";

    runDebouncedAction(btn, "⏳ Đang Calib Sàn...", () => {
      showToast(`📐 Đang khởi chạy Auto Floor Calibrator cho [${floorName}] trong tmux 'agv_calib'...`);
      return fetch("/api/supervisor/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          service_name: "agv_calib",
          params: { floor_name: floorName },
        }),
      })
        .then((r) => r.json())
        .then((res) => {
          if (res && res.success) {
            showToast("✅ Đã bật Auto Floor Calibrator! Xe sẽ tự chạy test độ trượt.");
            updateTmuxLogs();
          } else {
            showToast(`Lỗi calib: ${res?.message || "Thất bại"}`, true);
          }
        })
        .catch((err) => showToast(`Lỗi: ${err}`, true));
    });
  });

  // Chạy Tune Network & EKF Offset
  document.getElementById("btnRunNetworkEkfTune")?.addEventListener("click", () => {
    const btn = document.getElementById("btnRunNetworkEkfTune");
    runDebouncedAction(btn, "⏳ Đang đo RTT & EKF...", () => {
      showToast("📶 Đang đo độ trễ mạng và cân chỉnh EKF Offset trong tmux 'agv_ekf_tune'...");
      return fetch("/api/supervisor/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ service_name: "agv_ekf_tune" }),
      })
        .then((r) => r.json())
        .then((res) => {
          if (res && res.success) {
            showToast("✅ Đã bật Network & EKF Tuner! Xem kết quả tại khung TMUX logs.");
            updateTmuxLogs();
          } else {
            showToast(`Lỗi tune: ${res?.message || "Thất bại"}`, true);
          }
        })
        .catch((err) => showToast(`Lỗi: ${err}`, true));
    });
  });

  // Test Nav2 Docking
  document.getElementById("btnTestNav2Dock")?.addEventListener("click", () => {
    const btn = document.getElementById("btnTestNav2Dock");
    runDebouncedAction(btn, "⏳ Đang test docking...", () => {
      return fetch("/api/nav/dock", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({}),
      })
        .then((r) => r.json())
        .then(() => {
          showToast("🎯 Đang thực hiện kiểm thử tự hành Nav2 về Dock sạc...");
        })
        .catch((err) => showToast(`Lỗi: ${err}`, true));
    });
  });

  // 9. Tab 4: Reports Summary & KPI Dashboard
  function loadReportsSummary() {
    fetch("/api/reports/summary")
      .then((r) => r.json())
      .then((data) => {
        const kpiOrders = document.getElementById("kpiTotalOrders");
        const kpiComp = document.getElementById("kpiCompletedOrders");
        const kpiCompRate = document.getElementById("kpiCompletionRate");
        const kpiUtil = document.getElementById("kpiUtilizationRate");
        const kpiRacks = document.getElementById("kpiRacksOccupied");
        const kpiDist = document.getElementById("kpiTotalDist");

        if (kpiOrders) kpiOrders.innerText = data.total_orders;
        if (kpiComp) kpiComp.innerText = data.completed_orders;
        if (kpiCompRate) kpiCompRate.innerText = `Tỷ lệ: ${data.completion_rate}%`;
        if (kpiUtil) kpiUtil.innerText = `${data.utilization_rate}%`;
        if (kpiRacks) kpiRacks.innerText = `${data.occupied_racks} / ${data.total_racks} Kệ`;
        if (kpiDist) kpiDist.innerText = data.total_distance.toFixed(2);

        // Render mission logs
        const tbody = document.getElementById("missionLogsTableBody");
        if (tbody) {
          tbody.innerHTML = "";
          const logs = data.recent_missions || [];
          if (logs.length === 0) {
            tbody.innerHTML = `<tr><td colspan="6" style="text-align: center; color: var(--text-muted); padding: 14px;">Chưa có lịch sử di chuyển nào được ghi nhận.</td></tr>`;
          } else {
            logs.forEach((m) => {
              const tr = document.createElement("tr");
              const stClass = m.status.toLowerCase();
              tr.innerHTML = `
                <td style="font-family: var(--font-mono); font-weight: 700;">#LOG_${m.id}</td>
                <td>${m.order_id ? `#${m.order_id}` : "--"}</td>
                <td style="font-family: var(--font-mono);">${m.distance ? m.distance.toFixed(2) + " m" : "0.00 m"}</td>
                <td>${m.v_bat_start ? m.v_bat_start.toFixed(2) + "V" : "--"} ➔ ${m.v_bat_end ? m.v_bat_end.toFixed(2) + "V" : "--"}</td>
                <td><span class="badge-status ${stClass}">${m.status}</span></td>
                <td style="font-size: 0.72rem; color: var(--text-dim);">${m.timestamp || "--"}</td>
              `;
              tbody.appendChild(tr);
            });
          }
        }
      })
      .catch((err) => console.error("Error loading reports summary:", err));
  }

  document.getElementById("btnRefreshReports")?.addEventListener("click", () => {
    loadReportsSummary();
    showToast("📊 Đã cập nhật số liệu báo cáo KPI");
  });

  // Initial loads
  loadWarehouseData();
  loadAvailableMaps();
  updateTmuxLogs();
  loadReportsSummary();
});
