/**
 * Digital Twin 2.5D Visualization of AGV X-Y-Z Lift Mechanism (CLO1).
 * Animates vertical elevation (Z-axis) and gripper clamping status.
 */

class DigitalTwinXYZ {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    if (!this.canvas) return;
    this.ctx = this.canvas.getContext("2d");

    this.zHeight = 0.2; // 0.0 to 1.0 (0% to 100%)
    this.targetZ = 0.2;
    this.isClamped = false;
    this.hasPallet = true;

    this.resize();
    window.addEventListener("resize", () => this.resize());
    this.startLoop();
  }

  resize() {
    if (!this.canvas) return;
    const rect = this.canvas.parentElement.getBoundingClientRect();
    this.canvas.width = rect.width;
    this.canvas.height = rect.height;
  }

  setZ(val) {
    this.targetZ = Math.max(0.0, Math.min(1.0, val));
  }

  toggleClamp() {
    this.isClamped = !this.isClamped;
  }

  startLoop() {
    const loop = () => {
      // Smooth interpolation
      this.zHeight += (this.targetZ - this.zHeight) * 0.08;
      this.draw();
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  draw() {
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;

    // Background
    ctx.fillStyle = "#090d16";
    ctx.fillRect(0, 0, w, h);

    // Grid lines
    ctx.strokeStyle = "rgba(56, 189, 248, 0.06)";
    for (let y = 0; y < h; y += 20) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    const centerX = w / 2;
    const baseY = h - 30;
    const maxTravel = h - 80;
    const carriageY = baseY - this.zHeight * maxTravel;

    // Base AGV Mount Plate
    ctx.fillStyle = "#1e293b";
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2;
    ctx.fillRect(centerX - 60, baseY, 120, 15);
    ctx.strokeRect(centerX - 60, baseY, 120, 15);

    // Mast Rails (Vertical Guides)
    ctx.strokeStyle = "rgba(255, 255, 255, 0.2)";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(centerX - 40, baseY);
    ctx.lineTo(centerX - 40, 25);
    ctx.moveTo(centerX + 40, baseY);
    ctx.lineTo(centerX + 40, 25);
    ctx.stroke();

    // Telescopic Lift Carriage
    ctx.fillStyle = "#0284c7";
    ctx.strokeStyle = "#00f0ff";
    ctx.lineWidth = 2;
    ctx.shadowColor = "#00f0ff";
    ctx.shadowBlur = 8;
    ctx.fillRect(centerX - 50, carriageY - 10, 100, 20);
    ctx.strokeRect(centerX - 50, carriageY - 10, 100, 20);
    ctx.shadowBlur = 0;

    // Gripper Arms
    const gripGap = this.isClamped ? 35 : 55;
    ctx.fillStyle = this.isClamped ? "#10b981" : "#f59e0b";
    // Left fork
    ctx.fillRect(centerX - gripGap - 6, carriageY - 24, 6, 28);
    // Right fork
    ctx.fillRect(centerX + gripGap, carriageY - 24, 6, 28);

    // Pallet Simulation (if present)
    if (this.hasPallet) {
      ctx.fillStyle = "#b45309";
      ctx.strokeStyle = "#d97706";
      ctx.fillRect(centerX - 35, carriageY - 32, 70, 22);
      ctx.strokeRect(centerX - 35, carriageY - 32, 70, 22);
      ctx.fillStyle = "#fef3c7";
      ctx.font = "9px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("PALLET", centerX, carriageY - 18);
    }

    // Readout Text
    ctx.fillStyle = "rgba(0, 240, 255, 0.9)";
    ctx.font = "bold 10px JetBrains Mono, monospace";
    ctx.textAlign = "left";
    ctx.fillText(`TRỤC Z: ${(this.zHeight * 100).toFixed(0)}%`, 10, 32);
    ctx.fillStyle = this.isClamped ? "#10b981" : "#f59e0b";
    ctx.fillText(`KẸP: ${this.isClamped ? "ĐÃ KHÓA" : "MỞ"}`, 10, 46);
  }
}

window.DigitalTwinXYZ = DigitalTwinXYZ;
