/**
 * Interactive 2D Warehouse Map Renderer for AGV Mecanum Web SCADA.
 * Supports:
 * - Real ROS 2 Occupancy Grid SLAM Map Rendering (.yaml + .pgm from robot)
 * - Pan, Zoom, World-to-Canvas coordinate transforms
 * - Dynamic Rack state visualization
 * - Touch-to-Go Nav2 Goal dispatch
 */

class CanvasMap {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    if (!this.canvas) return;
    this.ctx = this.canvas.getContext("2d");

    // Coordinate transforms: world meters -> canvas pixels
    this.scale = 65; // pixels per meter
    this.panX = 0;
    this.panY = 0;
    this.isDragging = false;
    this.dragStartX = 0;
    this.dragStartY = 0;

    // Robot state
    this.robotPose = { x: 0, y: 0, yaw: 0 };
    this.racks = [];
    this.stations = {
      charging_dock: [0.0, 0.0, 0.0],
      inbound_station: [1.2, 1.2, 0.0],
      outbound_station: [-1.2, 1.2, 0.0],
    };

    this.navGoal = null;
    this.mapImage = new Image();
    this.mapMeta = null;
    this.isMapLoaded = false;

    // Rotation & Tools & Live SLAM
    this.rotation = 0; // radian
    this.currentTool = "navigate"; // "navigate" | "pose_estimate"
    this.poseStart = null;
    this.poseCurrent = null;
    this.isLiveMapping = false;
    this.liveMapTimer = null;
    this.liveMapSeq = -1;
    this.lidarPoints = []; // 2D [lx, ly] scan points in robot frame

    this.initEvents();
    this.resize();
    window.addEventListener("resize", () => this.resize());
    this.loadActiveMap();
    this.startRenderLoop();
  }

  loadActiveMap() {
    fetch("/api/map/active")
      .then((r) => r.json())
      .then((meta) => {
        this.mapMeta = meta;
        this.mapImage.onload = () => {
          this.isMapLoaded = true;
          this.centerOnMap();
        };
        this.mapImage.src = `/api/map/image?id=${meta.id}&t=${Date.now()}`;
      })
      .catch((err) => console.warn("Could not load active map:", err));
  }

  centerOnMap() {
    if (!this.canvas || !this.mapMeta) return;
    const mapW = this.mapMeta.width * this.mapMeta.resolution;
    const mapH = this.mapMeta.height * this.mapMeta.resolution;

    // Auto-fit scale to canvas
    const padding = 1.35;
    const scaleX = this.canvas.width / (mapW * padding);
    const scaleY = this.canvas.height / (mapH * padding);
    this.scale = Math.max(35, Math.min(160, Math.min(scaleX, scaleY)));

    // Map center in ROS world coordinates
    const centerX = this.mapMeta.origin[0] + mapW / 2;
    const centerY = this.mapMeta.origin[1] + mapH / 2;

    // Center screen on map center
    this.panX = this.canvas.width / 2 - centerX * this.scale;
    this.panY = this.canvas.height / 2 + centerY * this.scale;
  }

  resize() {
    if (!this.canvas) return;
    const rect = this.canvas.parentElement.getBoundingClientRect();
    this.canvas.width = rect.width;
    this.canvas.height = rect.height;
    if (this.panX === 0 && this.panY === 0) {
      if (this.isMapLoaded) {
        this.centerOnMap();
      } else {
        this.panX = this.canvas.width / 2;
        this.panY = this.canvas.height / 2;
      }
    }
  }

  rotateLeft(rad = Math.PI / 2) {
    this.rotation = (this.rotation - rad) % (Math.PI * 2);
  }

  rotateRight(rad = Math.PI / 2) {
    this.rotation = (this.rotation + rad) % (Math.PI * 2);
  }

  resetRotation() {
    this.rotation = 0;
  }

  setTool(tool) {
    this.currentTool = tool;
    this.poseStart = null;
    this.poseCurrent = null;
    if (this.canvas) {
      this.canvas.style.cursor = tool === "pose_estimate" ? "crosshair" : "default";
    }
    if (window.showToast) {
      if (tool === "pose_estimate") {
        window.showToast("📍 Chế độ 2D Pose Estimate: Bấm chuột trái kéo hướng xe để đặt vị trí!");
      } else if (tool === "navigate") {
        window.showToast("🎯 Chế độ Dẫn Đường (Nav2): Chuột phải hoặc chạm 2 lần để chọn đích!");
      }
    }
  }

  toggleLiveMapping(enable) {
    if (enable === undefined) {
      this.isLiveMapping = !this.isLiveMapping;
    } else {
      this.isLiveMapping = !!enable;
    }

    if (this.liveMapTimer) {
      clearInterval(this.liveMapTimer);
      this.liveMapTimer = null;
    }

    const btnToggle = document.getElementById("btnToggleLiveMap");

    if (this.isLiveMapping) {
      if (btnToggle) {
        btnToggle.classList.add("scada-btn-success");
        btnToggle.style.borderColor = "#10b981";
        btnToggle.innerHTML = "🔴 Live SLAM: BẬT";
      }
      const fetchLive = () => {
        fetch("/api/map/live")
          .then((r) => r.json())
          .then((data) => {
            if (data && data.available && data.meta && data.seq !== this.liveMapSeq) {
              this.liveMapSeq = data.seq;
              this.mapMeta = data.meta;
              this.isMapLoaded = true;
              this.mapImage.src = "/api/map/live_image?t=" + Date.now();
            }
          })
          .catch((err) => console.warn("Live map error:", err));
      };
      fetchLive();
      this.liveMapTimer = setInterval(fetchLive, 1000);
      if (window.showToast) window.showToast("📡 Đã BẬT chế độ Live SLAM Mapping!");
    } else {
      if (btnToggle) {
        btnToggle.classList.remove("scada-btn-success");
        btnToggle.style.borderColor = "";
        btnToggle.innerHTML = "📡 Live SLAM";
      }
      if (window.showToast) window.showToast("📡 Đã TẮT Live SLAM Mapping, tải lại bản đồ tĩnh.");
      this.loadActiveMap();
    }
    return this.isLiveMapping;
  }

  worldToScreen(wx, wy) {
    // Standard ROS: +X forward/right, +Y left/up
    // Apply scale, coordinate flip, and rotation around canvas pan origin
    const xRel = wx * this.scale;
    const yRel = -wy * this.scale;
    const cos = Math.cos(this.rotation);
    const sin = Math.sin(this.rotation);
    const xRot = xRel * cos - yRel * sin;
    const yRot = xRel * sin + yRel * cos;
    return { x: this.panX + xRot, y: this.panY + yRot };
  }

  screenToWorld(sx, sy) {
    const dx = sx - this.panX;
    const dy = sy - this.panY;
    const cos = Math.cos(-this.rotation);
    const sin = Math.sin(-this.rotation);
    const xRot = dx * cos - dy * sin;
    const yRot = dx * sin + dy * cos;
    return { x: xRot / this.scale, y: -yRot / this.scale };
  }

  initEvents() {
    this.canvas.addEventListener("mousedown", (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const clickX = e.clientX - rect.left;
      const clickY = e.clientY - rect.top;

      if (this.currentTool === "pose_estimate" && e.button === 0) {
        // Start 2D pose estimation
        const worldPos = this.screenToWorld(clickX, clickY);
        this.poseStart = {
          screen: { x: clickX, y: clickY },
          world: worldPos,
        };
        this.poseCurrent = {
          screen: { x: clickX, y: clickY },
          world: worldPos,
        };
        return;
      }

      if (e.button === 0) {
        this.isDragging = true;
        this.dragStartX = e.clientX - this.panX;
        this.dragStartY = e.clientY - this.panY;
      }
    });

    window.addEventListener("mousemove", (e) => {
      if (this.currentTool === "pose_estimate" && this.poseStart) {
        const rect = this.canvas.getBoundingClientRect();
        const curX = e.clientX - rect.left;
        const curY = e.clientY - rect.top;
        this.poseCurrent = {
          screen: { x: curX, y: curY },
          world: this.screenToWorld(curX, curY),
        };
        return;
      }

      if (this.isDragging) {
        this.panX = e.clientX - this.dragStartX;
        this.panY = e.clientY - this.dragStartY;
      }
    });

    window.addEventListener("mouseup", (e) => {
      if (this.currentTool === "pose_estimate" && this.poseStart) {
        const rect = this.canvas.getBoundingClientRect();
        const endX = e.clientX - rect.left;
        const endY = e.clientY - rect.top;
        const worldEnd = this.screenToWorld(endX, endY);
        const worldStart = this.poseStart.world;

        // Calculate heading yaw angle in radians
        let yaw = Math.atan2(worldEnd.y - worldStart.y, worldEnd.x - worldStart.x);
        if (Math.hypot(endX - this.poseStart.screen.x, endY - this.poseStart.screen.y) < 5) {
          yaw = 0.0;
        }

        this.sendInitialPose(worldStart.x, worldStart.y, yaw);

        this.poseStart = null;
        this.poseCurrent = null;
        this.setTool("navigate");
        return;
      }

      this.isDragging = false;
    });

    // Touch drag for mobile
    this.canvas.addEventListener("touchstart", (e) => {
      if (e.touches.length === 1) {
        this.isDragging = true;
        this.dragStartX = e.touches[0].clientX - this.panX;
        this.dragStartY = e.touches[0].clientY - this.panY;
      }
    });

    this.canvas.addEventListener("touchmove", (e) => {
      if (this.isDragging && e.touches.length === 1) {
        this.panX = e.touches[0].clientX - this.dragStartX;
        this.panY = e.touches[0].clientY - this.dragStartY;
      }
    });

    this.canvas.addEventListener("touchend", () => {
      this.isDragging = false;
    });

    // Zoom on wheel
    this.canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      const zoomFactor = e.deltaY < 0 ? 1.1 : 0.9;
      this.scale = Math.max(25, Math.min(260, this.scale * zoomFactor));
    });

    // Right-click or Double-click to set Nav2 Goal
    this.canvas.addEventListener("contextmenu", (e) => {
      e.preventDefault();
      const rect = this.canvas.getBoundingClientRect();
      const clickX = e.clientX - rect.left;
      const clickY = e.clientY - rect.top;
      const world = this.screenToWorld(clickX, clickY);
      this.sendNavGoal(world.x, world.y, 0.0);
    });

    let lastTap = 0;
    this.canvas.addEventListener("touchend", (e) => {
      const now = Date.now();
      if (now - lastTap < 300) {
        const touch = e.changedTouches[0];
        const rect = this.canvas.getBoundingClientRect();
        const touchX = touch.clientX - rect.left;
        const touchY = touch.clientY - rect.top;
        const world = this.screenToWorld(touchX, touchY);
        this.sendNavGoal(world.x, world.y, 0.0);
      }
      lastTap = now;
    });
  }

  sendNavGoal(x, y, yaw = 0.0) {
    this.navGoal = { x, y, yaw };
    fetch("/api/nav/goal", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        x: Number(x.toFixed(3)),
        y: Number(y.toFixed(3)),
        yaw: Number(yaw.toFixed(3)),
      }),
    })
      .then((r) => r.json())
      .then(() => {
        if (window.showToast) {
          window.showToast(`🎯 Đã gửi đích Nav2: (${x.toFixed(2)}, ${y.toFixed(2)})`);
        }
      })
      .catch((err) => console.error("Error setting goal:", err));
  }

  sendInitialPose(x, y, yaw = 0.0) {
    this.robotPose = { x, y, yaw };
    fetch("/api/nav/initial_pose", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        x: Number(x.toFixed(3)),
        y: Number(y.toFixed(3)),
        yaw: Number(yaw.toFixed(3)),
      }),
    })
      .then((r) => r.json())
      .then(() => {
        const deg = (yaw * 180 / Math.PI).toFixed(1);
        if (window.showToast) {
          window.showToast(`📍 Đã đặt 2D Pose Estimate: (${x.toFixed(2)}, ${y.toFixed(2)} | Yaw: ${deg}°)`);
        }
      })
      .catch((err) => console.error("Error setting initial pose:", err));
  }

  updateRobotPose(x, y, yaw) {
    this.robotPose = { x, y, yaw };
  }

  updateLidarPoints(points) {
    if (Array.isArray(points)) {
      this.lidarPoints = points;
    }
  }

  updateRacks(racks) {
    this.racks = racks;
  }

  startRenderLoop() {
    const render = () => {
      this.draw();
      requestAnimationFrame(render);
    };
    requestAnimationFrame(render);
  }

  draw() {
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;

    // 1. Deep Cyber Dark Background
    ctx.fillStyle = "#070b15";
    ctx.fillRect(0, 0, w, h);

    // 2. Coordinate Grid Lines
    ctx.strokeStyle = "rgba(56, 189, 248, 0.07)";
    ctx.lineWidth = 1;
    const gridStep = this.scale;
    const startX = this.panX % gridStep;
    const startY = this.panY % gridStep;

    for (let x = startX; x < w; x += gridStep) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }
    for (let y = startY; y < h; y += gridStep) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    // 3. Render Real ROS 2 Occupancy Grid Map (Walls & Rooms)
    if (this.isMapLoaded && this.mapImage && this.mapMeta) {
      const origX = this.mapMeta.origin[0];
      const origY = this.mapMeta.origin[1];
      const mapW = this.mapMeta.width * this.mapMeta.resolution;
      const mapH = this.mapMeta.height * this.mapMeta.resolution;

      // Coordinate transform with rotation around panX, panY
      ctx.save();
      ctx.translate(this.panX, this.panY);
      ctx.rotate(this.rotation);

      const localX = origX * this.scale;
      const localY = -(origY + mapH) * this.scale;
      const sWidth = mapW * this.scale;
      const sHeight = mapH * this.scale;

      // Map bounding frame
      ctx.strokeStyle = "rgba(0, 240, 255, 0.4)";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(localX, localY, sWidth, sHeight);

      // Draw stylized map
      ctx.drawImage(this.mapImage, localX, localY, sWidth, sHeight);

      // Map Label Header
      ctx.fillStyle = "rgba(0, 240, 255, 0.85)";
      ctx.font = "bold 10px JetBrains Mono, monospace";
      ctx.textAlign = "left";
      ctx.fillText(
        `🗺️ BẢN ĐỒ: ${this.mapMeta.name || this.mapMeta.id} (${mapW.toFixed(1)}m × ${mapH.toFixed(1)}m)`,
        localX + 6,
        localY - 6
      );

      ctx.restore();
    }

    // 4. World Origin Axes (0,0) - rotated by this.rotation
    const origin = this.worldToScreen(0, 0);
    ctx.save();
    ctx.translate(origin.x, origin.y);
    ctx.rotate(this.rotation);
    ctx.lineWidth = 2;
    // X Axis (Red)
    ctx.strokeStyle = "rgba(239, 68, 68, 0.75)";
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(35, 0);
    ctx.stroke();

    // Y Axis (Green, note canvas up is -y)
    ctx.strokeStyle = "rgba(16, 185, 129, 0.75)";
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(0, -35);
    ctx.stroke();
    ctx.restore();

    // 5. Stations (Dock Sạc, Trạm Nhập, Trạm Xuất)
    if (this.stations.charging_dock) {
      const p = this.worldToScreen(this.stations.charging_dock[0], this.stations.charging_dock[1]);
      ctx.fillStyle = "rgba(245, 158, 11, 0.25)";
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#f59e0b";
      ctx.font = "bold 9px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("⚡ DOCK SẠC", p.x, p.y - 18);
    }
    if (this.stations.inbound_station) {
      const p = this.worldToScreen(this.stations.inbound_station[0], this.stations.inbound_station[1]);
      ctx.fillStyle = "rgba(56, 189, 248, 0.25)";
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#38bdf8";
      ctx.font = "bold 9px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("📥 TRẠM NHẬP", p.x, p.y - 18);
    }
    if (this.stations.outbound_station) {
      const p = this.worldToScreen(this.stations.outbound_station[0], this.stations.outbound_station[1]);
      ctx.fillStyle = "rgba(192, 132, 252, 0.25)";
      ctx.strokeStyle = "#c084fc";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#c084fc";
      ctx.font = "bold 9px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("📤 TRẠM XUẤT", p.x, p.y - 18);
    }

    // 6. Warehouse Racks
    this.racks.forEach((rack) => {
      const p = this.worldToScreen(rack.x, rack.y);
      const isOccupied = rack.status === "OCCUPIED";
      const rackW = 0.55 * this.scale;
      const rackH = 0.35 * this.scale;

      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.rotate(this.rotation - rack.yaw);

      ctx.fillStyle = isOccupied ? "rgba(245, 158, 11, 0.3)" : "rgba(16, 185, 129, 0.25)";
      ctx.strokeStyle = isOccupied ? "#f59e0b" : "#10b981";
      ctx.lineWidth = 2;
      ctx.fillRect(-rackW / 2, -rackH / 2, rackW, rackH);
      ctx.strokeRect(-rackW / 2, -rackH / 2, rackW, rackH);

      ctx.fillStyle = "#fff";
      ctx.font = "bold 9px JetBrains Mono, monospace";
      ctx.textAlign = "center";
      ctx.fillText(rack.rack_id, 0, 3);
      ctx.restore();
    });

    // 7. Nav2 Target Goal Marker (if active)
    if (this.navGoal) {
      const g = this.worldToScreen(this.navGoal.x, this.navGoal.y);
      ctx.strokeStyle = "#ef4444";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(g.x, g.y, 10, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = "#ef4444";
      ctx.font = "bold 9px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("🎯 ĐÍCH ĐẾN", g.x, g.y - 14);
    }

    // 7.5 Real-Time RPLIDAR C1 Laser Scan Beams & Obstacle Points
    if (this.lidarPoints && this.lidarPoints.length > 0) {
      const cosYaw = Math.cos(this.robotPose.yaw);
      const sinYaw = Math.sin(this.robotPose.yaw);
      const rScr = this.worldToScreen(this.robotPose.x, this.robotPose.y);

      ctx.save();

      // A. Semi-transparent laser rays fan (Neon Red)
      ctx.lineWidth = 1;
      ctx.strokeStyle = "rgba(255, 45, 85, 0.09)";
      ctx.beginPath();
      for (let i = 0; i < this.lidarPoints.length; i += 2) {
        const pt = this.lidarPoints[i];
        const lx = pt[0];
        const ly = pt[1];
        const wx = this.robotPose.x + lx * cosYaw - ly * sinYaw;
        const wy = this.robotPose.y + lx * sinYaw + ly * cosYaw;
        const p = this.worldToScreen(wx, wy);
        ctx.moveTo(rScr.x, rScr.y);
        ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();

      // B. Obstacle Points (Point Cloud: Red Laser Particles with Specular Core)
      for (let i = 0; i < this.lidarPoints.length; i++) {
        const pt = this.lidarPoints[i];
        const lx = pt[0];
        const ly = pt[1];
        const d = Math.hypot(lx, ly);
        const wx = this.robotPose.x + lx * cosYaw - ly * sinYaw;
        const wy = this.robotPose.y + lx * sinYaw + ly * cosYaw;
        const p = this.worldToScreen(wx, wy);

        // Hạt Laser Màu Đỏ Neon theo khoảng cách
        if (d < 0.35) {
          // Vật cản cực gần: Đỏ cảnh báo rực lửa (#ff003b)
          ctx.fillStyle = "#ff003b";
          ctx.shadowColor = "#ff003b";
          ctx.shadowBlur = 8;
        } else if (d < 0.70) {
          // Khoảng cách trung bình: Đỏ neon tươi (#ff2a5f)
          ctx.fillStyle = "#ff2a5f";
          ctx.shadowColor = "#ff2a5f";
          ctx.shadowBlur = 6;
        } else {
          // Điểm quét xa: Đỏ laser rực rỡ (#ef4444)
          ctx.fillStyle = "#ef4444";
          ctx.shadowColor = "#ef4444";
          ctx.shadowBlur = 4;
        }

        // Vòng ngoài hạt laser
        ctx.beginPath();
        ctx.arc(p.x, p.y, 2.6, 0, Math.PI * 2);
        ctx.fill();

        // Điểm tâm sáng phản chiếu laser (specular laser reflection core)
        ctx.fillStyle = "#ffe4e6";
        ctx.beginPath();
        ctx.arc(p.x, p.y, 0.9, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.shadowBlur = 0;
      ctx.restore();
    }

    // 8. Real AGV Mecanum Chassis Position & Orientation
    const rPos = this.worldToScreen(this.robotPose.x, this.robotPose.y);
    const agvW = 0.26 * this.scale;
    const agvL = 0.32 * this.scale;

    ctx.save();
    ctx.translate(rPos.x, rPos.y);
    ctx.rotate(this.rotation - this.robotPose.yaw);

    // Chassis Glow
    ctx.shadowColor = "#00f0ff";
    ctx.shadowBlur = 12;
    ctx.fillStyle = "rgba(0, 240, 255, 0.3)";
    ctx.strokeStyle = "#00f0ff";
    ctx.lineWidth = 2;
    ctx.fillRect(-agvL / 2, -agvW / 2, agvL, agvW);
    ctx.strokeRect(-agvL / 2, -agvW / 2, agvL, agvW);
    ctx.shadowBlur = 0;

    // Heading Arrow
    ctx.fillStyle = "#00f0ff";
    ctx.beginPath();
    ctx.moveTo(agvL / 2 + 6, 0);
    ctx.lineTo(agvL / 4, -agvW / 3);
    ctx.lineTo(agvL / 4, agvW / 3);
    ctx.closePath();
    ctx.fill();

    // Mecanum 4 Wheels
    ctx.fillStyle = "#ff9f0a";
    const whW = agvL * 0.25;
    const whH = agvW * 0.18;
    ctx.fillRect(agvL / 4 - whW / 2, -agvW / 2 - whH, whW, whH);
    ctx.fillRect(agvL / 4 - whW / 2, agvW / 2, whW, whH);
    ctx.fillRect(-agvL / 4 - whW / 2, -agvW / 2 - whH, whW, whH);
    ctx.fillRect(-agvL / 4 - whW / 2, agvW / 2, whW, whH);

    ctx.restore();

    // 9. Interactive Pose Estimate Drag Arrow (when active)
    if (this.currentTool === "pose_estimate" && this.poseStart && this.poseCurrent) {
      const p1 = this.poseStart.screen;
      const p2 = this.poseCurrent.screen;
      const dx = p2.x - p1.x;
      const dy = p2.y - p1.y;
      const dist = Math.hypot(dx, dy);

      ctx.save();
      // Draw base circle
      ctx.fillStyle = "#f59e0b";
      ctx.beginPath();
      ctx.arc(p1.x, p1.y, 6, 0, Math.PI * 2);
      ctx.fill();

      // World heading angle
      const w1 = this.poseStart.world;
      const w2 = this.poseCurrent.world;
      const yawRad = Math.atan2(w2.y - w1.y, w2.x - w1.x);
      const yawDeg = (yawRad * 180 / Math.PI).toFixed(1);

      if (dist > 8) {
        // Line & Arrow
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();

        const angle = Math.atan2(dy, dx);
        const headLen = 14;
        ctx.fillStyle = "#f59e0b";
        ctx.beginPath();
        ctx.moveTo(p2.x, p2.y);
        ctx.lineTo(p2.x - headLen * Math.cos(angle - Math.PI / 6), p2.y - headLen * Math.sin(angle - Math.PI / 6));
        ctx.lineTo(p2.x - headLen * Math.cos(angle + Math.PI / 6), p2.y - headLen * Math.sin(angle + Math.PI / 6));
        ctx.closePath();
        ctx.fill();
      }

      // Tooltip Text
      ctx.fillStyle = "#030712";
      ctx.fillRect(p2.x + 10, p2.y - 25, 140, 36);
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 1;
      ctx.strokeRect(p2.x + 10, p2.y - 25, 140, 36);

      ctx.fillStyle = "#f59e0b";
      ctx.font = "bold 10px JetBrains Mono, monospace";
      ctx.textAlign = "left";
      ctx.fillText(`📍 X:${w1.x.toFixed(2)}, Y:${w1.y.toFixed(2)}`, p2.x + 14, p2.y - 12);
      ctx.fillText(`🧭 Yaw: ${yawDeg}°`, p2.x + 14, p2.y + 3);
      ctx.restore();
    }

    // 10. Sensor & Live SLAM HUD Overlay
    ctx.save();
    let hudY = 32;
    if (this.lidarPoints && this.lidarPoints.length > 0) {
      ctx.fillStyle = "rgba(255, 45, 85, 0.95)";
      ctx.shadowColor = "#ff2d55";
      ctx.shadowBlur = 8;
      ctx.beginPath();
      ctx.arc(28, hudY - 3, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.shadowBlur = 0;

      ctx.fillStyle = "#ff2d55";
      ctx.font = "bold 11px JetBrains Mono, monospace";
      ctx.textAlign = "left";
      ctx.fillText(`📡 RPLIDAR C1: ${this.lidarPoints.length} ĐIỂM QUÉT (360°)`, 40, hudY);
      hudY += 22;
    }

    if (this.isLiveMapping) {
      ctx.fillStyle = "rgba(239, 68, 68, 0.9)";
      ctx.shadowColor = "#ef4444";
      ctx.shadowBlur = 10;
      ctx.beginPath();
      ctx.arc(28, hudY - 3, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.shadowBlur = 0;

      ctx.fillStyle = "#ef4444";
      ctx.font = "bold 11px JetBrains Mono, monospace";
      ctx.textAlign = "left";
      ctx.fillText("🔴 LIVE SLAM MAPPING (ĐANG QUÉT MỞ RỘNG BẢN ĐỒ)", 40, hudY);
    }
    ctx.restore();
  }
}

window.CanvasMap = CanvasMap;
