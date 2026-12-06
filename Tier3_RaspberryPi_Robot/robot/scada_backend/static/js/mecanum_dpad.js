/**
 * Virtual Mecanum D-Pad for Omnidirectional Control.
 * Supports lateral strafing (vy), forward/backward (vx), diagonals, and rotation (wz).
 * Can be shown/hidden on demand (for gamepad or autonomous mode).
 */

class MecanumDPad {
  constructor(containerId) {
    this.container = document.getElementById(containerId);
    if (!this.container) return;

    this.activeCmd = { vx: 0.0, vy: 0.0, wz: 0.0 };
    this.intervalId = null;
    this.visible = true;

    this.init();
  }

  init() {
    this.container.innerHTML = `
      <div class="dpad-header">
        <span>🕹️ TAY LÁI ẢO</span>
        <button class="dpad-close-btn" id="btnCloseDpad" title="Ẩn tay lái ảo">✕</button>
      </div>
      <div class="dpad-grid">
        <button class="dpad-btn" data-vx="0.12" data-vy="0.12" data-wz="0" title="Chéo tới-trái">↖</button>
        <button class="dpad-btn" data-vx="0.18" data-vy="0" data-wz="0" title="Tiến tới">▲</button>
        <button class="dpad-btn" data-vx="0.12" data-vy="-0.12" data-wz="0" title="Chéo tới-phải">↗</button>

        <button class="dpad-btn strafe" data-vx="0" data-vy="0.18" data-wz="0" title="Dạt ngang trái">◀</button>
        <button class="dpad-btn dpad-center" data-stop="true" title="Dừng tại chỗ">STOP</button>
        <button class="dpad-btn strafe" data-vx="0" data-vy="-0.18" data-wz="0" title="Dạt ngang phải">▶</button>

        <button class="dpad-btn" data-vx="-0.12" data-vy="0.12" data-wz="0" title="Chéo lùi-trái">↙</button>
        <button class="dpad-btn" data-vx="-0.18" data-vy="0" data-wz="0" title="Lùi lại">▼</button>
        <button class="dpad-btn" data-vx="-0.12" data-vy="-0.12" data-wz="0" title="Chéo lùi-phải">↘</button>
      </div>
      <div class="dpad-rot-row">
        <button class="dpad-rot-btn" data-vx="0" data-vy="0" data-wz="0.30">↺ Xoay Trái</button>
        <button class="dpad-rot-btn" data-vx="0" data-vy="0" data-wz="-0.30">↻ Xoay Phải</button>
      </div>
    `;

    // Close button
    const closeBtn = this.container.querySelector("#btnCloseDpad");
    if (closeBtn) {
      closeBtn.addEventListener("click", () => {
        this.hide();
        if (window.onDpadVisibilityChange) {
          window.onDpadVisibilityChange(false);
        }
      });
    }

    // Direction & rotation buttons
    const buttons = this.container.querySelectorAll(".dpad-btn, .dpad-rot-btn");
    buttons.forEach((btn) => {
      // Mouse events
      btn.addEventListener("mousedown", (e) => {
        e.preventDefault();
        this.handlePress(btn);
      });
      btn.addEventListener("mouseup", (e) => {
        e.preventDefault();
        this.handleRelease();
      });
      btn.addEventListener("mouseleave", () => this.handleRelease());

      // Touch events for mobile
      btn.addEventListener("touchstart", (e) => {
        e.preventDefault();
        this.handlePress(btn);
      });
      btn.addEventListener("touchend", (e) => {
        e.preventDefault();
        this.handleRelease();
      });
      btn.addEventListener("touchcancel", () => this.handleRelease());
    });
  }

  show() {
    this.visible = true;
    this.container.style.display = "flex";
  }

  hide() {
    this.visible = false;
    this.container.style.display = "none";
    this.sendStop();
  }

  toggle() {
    if (this.visible) {
      this.hide();
    } else {
      this.show();
    }
    return this.visible;
  }

  handlePress(btn) {
    if (btn.dataset.stop === "true") {
      this.sendStop();
      return;
    }
    const vx = parseFloat(btn.dataset.vx || 0);
    const vy = parseFloat(btn.dataset.vy || 0);
    const wz = parseFloat(btn.dataset.wz || 0);

    this.activeCmd = { vx, vy, wz };
    this.sendCmd(vx, vy, wz);

    if (this.intervalId) clearInterval(this.intervalId);
    this.intervalId = setInterval(() => {
      this.sendCmd(this.activeCmd.vx, this.activeCmd.vy, this.activeCmd.wz);
    }, 100);
  }

  handleRelease() {
    if (this.intervalId) {
      clearInterval(this.intervalId);
      this.intervalId = null;
    }
    this.sendStop();
  }

  sendCmd(vx, vy, wz) {
    fetch("/api/cmd_vel", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ vx, vy, wz }),
    }).catch(() => {});
  }

  sendStop() {
    this.activeCmd = { vx: 0.0, vy: 0.0, wz: 0.0 };
    this.sendCmd(0.0, 0.0, 0.0);
  }
}

window.MecanumDPad = MecanumDPad;
