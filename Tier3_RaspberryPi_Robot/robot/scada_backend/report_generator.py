"""
Report Generator module for AGV Mecanum Web SCADA (CLO2, CLO4).
Exports warehouse operations, order history, and AGV mission logs into
professional formatted Excel spreadsheets (.xlsx) and standalone HTML reports.
"""

import sqlite3
import pandas as pd

try:
    from Tier3_RaspberryPi_Robot.robot.scada_backend.database import get_connection
except ImportError:
    from scada_backend.database import get_connection



def generate_excel_report(db_path: str, output_path: str) -> str:
    """
    Generates an Excel workbook with sheets:
    - TongQuan: High-level KPI summary
    - DonHang: Orders breakdown
    - LichSuChuyenDi: AGV trajectory and mission details
    - ViTriKe: Warehouse racks state
    """
    with get_connection(db_path) as conn:
        df_orders = pd.read_sql_query("SELECT * FROM orders ORDER BY order_id DESC", conn)
        df_missions = pd.read_sql_query("SELECT * FROM mission_logs ORDER BY id DESC", conn)
        df_racks = pd.read_sql_query("SELECT * FROM racks ORDER BY rack_id ASC", conn)

    # Calculate KPIs
    total_orders = len(df_orders)
    completed_orders = len(df_orders[df_orders["status"] == "COMPLETED"]) if total_orders > 0 else 0
    total_dist = df_missions["distance"].sum() if not df_missions.empty else 0.0
    total_racks = len(df_racks)
    occupied_racks = len(df_racks[df_racks["status"] == "OCCUPIED"]) if total_racks > 0 else 0
    utilization_pct = (occupied_racks / total_racks * 100.0) if total_racks > 0 else 0.0

    kpi_data = {
        "Chỉ Số Vận Hành": [
            "Tổng số đơn hàng",
            "Đơn hàng hoàn tất",
            "Tỷ lệ hoàn thành (%)",
            "Tổng quãng đường di chuyển (m)",
            "Tổng số kệ hàng",
            "Số kệ đang chứa hàng",
            "Tỷ lệ lấp đầy kho (%)",
        ],
        "Giá Trị": [
            total_orders,
            completed_orders,
            f"{(completed_orders / total_orders * 100):.1f}%" if total_orders > 0 else "0.0%",
            f"{total_dist:.2f}",
            total_racks,
            occupied_racks,
            f"{utilization_pct:.1f}%",
        ]
    }
    df_kpi = pd.DataFrame(kpi_data)

    with pd.ExcelWriter(output_path, engine="openpyxl") as writer:
        df_kpi.to_excel(writer, sheet_name="TongQuan", index=False)
        df_orders.to_excel(writer, sheet_name="DonHang", index=False)
        df_missions.to_excel(writer, sheet_name="LichSuChuyenDi", index=False)
        df_racks.to_excel(writer, sheet_name="ViTriKe", index=False)

    return output_path


def generate_html_report(db_path: str) -> str:
    """Generates a standalone styled HTML report."""
    with get_connection(db_path) as conn:
        df_orders = pd.read_sql_query("SELECT * FROM orders ORDER BY order_id DESC", conn)
        df_missions = pd.read_sql_query("SELECT * FROM mission_logs ORDER BY id DESC", conn)
        df_racks = pd.read_sql_query("SELECT * FROM racks ORDER BY rack_id ASC", conn)

    total_orders = len(df_orders)
    completed = len(df_orders[df_orders["status"] == "COMPLETED"]) if total_orders > 0 else 0
    total_dist = df_missions["distance"].sum() if not df_missions.empty else 0.0

    html = f"""<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <title>Báo Cáo Vận Hành AGV Mecanum</title>
  <style>
    body {{ font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; background: #0f172a; color: #f8fafc; padding: 2rem; }}
    h1 {{ color: #00f0ff; border-bottom: 2px solid #00f0ff; padding-bottom: 0.5rem; }}
    .kpi-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 1rem; margin-bottom: 2rem; }}
    .kpi-card {{ background: #1e293b; padding: 1rem; border-radius: 8px; border: 1px solid #334155; }}
    .kpi-val {{ font-size: 1.8rem; font-weight: bold; color: #10b981; }}
    table {{ width: 100%; border-collapse: collapse; margin-top: 1rem; margin-bottom: 2rem; background: #1e293b; border-radius: 8px; overflow: hidden; }}
    th, td {{ padding: 10px 14px; text-align: left; border-bottom: 1px solid #334155; font-size: 0.9rem; }}
    th {{ background: #334155; color: #00f0ff; font-weight: 600; }}
    tr:hover {{ background: rgba(0, 240, 255, 0.05); }}
  </style>
</head>
<body>
  <h1>📊 BÁO CÁO VẬN HÀNH AGV MECANUM (SCADA AUTOMATION)</h1>
  <div class="kpi-grid">
    <div class="kpi-card"><div>Tổng Đơn Hàng</div><div class="kpi-val">{total_orders}</div></div>
    <div class="kpi-card"><div>Đơn Hoàn Thành</div><div class="kpi-val">{completed}</div></div>
    <div class="kpi-card"><div>Tổng Quãng Đường</div><div class="kpi-val">{total_dist:.2f} m</div></div>
  </div>

  <h2>1. Danh Sách Đơn Hàng</h2>
  {df_orders.to_html(classes="table", index=False) if not df_orders.empty else "<p>Chưa có đơn hàng nào.</p>"}

  <h2>2. Lịch Sử Chuyến Đi & Tiêu Thụ Pin</h2>
  {df_missions.to_html(classes="table", index=False) if not df_missions.empty else "<p>Chưa có dữ liệu hành trình.</p>"}

  <h2>3. Trạng Thái Ma Trận Kệ Hàng</h2>
  {df_racks.to_html(classes="table", index=False) if not df_racks.empty else "<p>Chưa có thông tin kệ.</p>"}
</body>
</html>
"""
    return html
