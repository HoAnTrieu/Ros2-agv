"""Xuất XLSX/HTML theo dữ liệu kho và lịch sử nhiệm vụ."""
from __future__ import annotations
from collections import Counter
from datetime import datetime
from html import escape
from pathlib import Path
from .core import Simulation


def snapshot(sim: Simulation) -> dict:
    stats = sim.wh.stats()
    return {"created": datetime.now().strftime("%d/%m/%Y %H:%M:%S"),
            "stats": stats,
            "inventory": [dict(row=r+1, col=c+1, sku=sim.wh.cells[r][c].sku,
                               product=sim.wh.cells[r][c].product,
                               reserved=sim.wh.cells[r][c].reserved_by)
                          for r, c in sim.wh.racks()],
            "tasks": [dict(task_id=j.task_id, action=j.action, sku=j.sku, product=j.product,
                           rack=f"R{j.rack[0]+1}:C{j.rack[1]+1}", status=j.status,
                           created=j.created_at, started=j.started_at, completed=j.completed_at,
                           sim_seconds=round(j.simulated_seconds, 2), distance=round(j.distance_m, 3),
                           error=j.error) for j in sim.jobs],
            "events": sim.logs,
            "robot": dict(x=round(sim.pose.x, 3), y=round(sim.pose.y, 3),
                          yaw=round(sim.pose.yaw, 3), x_odom=round(sim.odom.x, 3),
                          y_odom=round(sim.odom.y, 3), distance=round(sim.total_distance, 3),
                          sim_seconds=round(sim.clock, 2))}


def export_excel(sim: Simulation, path: str | Path) -> Path:
    from openpyxl import Workbook
    from openpyxl.styles import Font, PatternFill, Alignment
    from openpyxl.utils import get_column_letter
    data = snapshot(sim)
    wb = Workbook()
    overview = wb.active
    overview.title = "Tong quan"
    overview.append(["SMART WAREHOUSE SCADA - BÁO CÁO VẬN HÀNH"])
    overview.append(["Thời điểm xuất", data["created"]])
    for k, val in (("Tổng ô kệ", data["stats"]["racks"]), ("Đã có hàng", data["stats"]["used"]),
                   ("Ô trống", data["stats"]["free"]), ("Ô đặt trước", data["stats"]["reserved"]),
                   ("Số nhiệm vụ", len(data["tasks"])),
                   ("Nhiệm vụ hoàn thành", sum(t["status"] == "DONE" for t in data["tasks"])),
                   ("Thời gian mô phỏng (s)", data["robot"]["sim_seconds"]),
                   ("Quãng đường AGV (m)", data["robot"]["distance"])):
        overview.append([k, val])
    sheets = [
        ("Ton kho", ["Hàng", "Cột", "SKU", "Tên hàng", "Đặt trước"],
         [[r["row"], r["col"], r["sku"], r["product"], r["reserved"]] for r in data["inventory"]]),
        ("Nhiem vu", ["Mã nhiệm vụ", "Loại", "SKU", "Tên hàng", "Ô kho", "Trạng thái", "Tạo lúc", "Bắt đầu", "Hoàn thành", "Thời gian mô phỏng (s)", "Quãng đường (m)", "Lỗi"],
         [[t[k] for k in ("task_id", "action", "sku", "product", "rack", "status", "created", "started", "completed", "sim_seconds", "distance", "error")] for t in data["tasks"]]),
        ("Nhat ky", ["Thời gian", "Giây mô phỏng", "Loại", "Nhiệm vụ", "Chi tiết"],
         [[e.get(k, "") for k in ("time", "sim_time", "type", "task_id", "details")] for e in data["events"]])]
    for name, headers, rows in sheets:
        ws = wb.create_sheet(name)
        ws.append(headers)
        for record in rows:
            ws.append(record)
        ws.freeze_panes = "A2"
        ws.auto_filter.ref = ws.dimensions
    for ws in wb:
        first_row = 1
        for cell in ws[first_row]:
            cell.fill = PatternFill("solid", fgColor="0B2138")
            cell.font = Font(color="FFFFFF", bold=True)
            cell.alignment = Alignment(vertical="center")
        ws.row_dimensions[1].height = 28
        for column in ws.columns:
            col = list(column)
            width = min(48, max(13, *(len(str(c.value or "")) + 2 for c in col[:300])))
            ws.column_dimensions[get_column_letter(col[0].column)].width = width
        ws.sheet_view.showGridLines = False
    destination = Path(path)
    wb.save(destination)
    return destination


def export_html(sim: Simulation, path: str | Path) -> Path:
    data = snapshot(sim)
    def h(x): return escape(str(x))
    def table(headers, rows):
        return "<table><thead><tr>" + "".join(f"<th>{h(x)}</th>" for x in headers) + "</tr></thead><tbody>" + "".join(
            "<tr>" + "".join(f"<td>{h(x)}</td>" for x in row) + "</tr>" for row in rows) + "</tbody></table>"
    counts = data["stats"]
    tasks = data["tasks"]
    inventory = data["inventory"]
    metrics = [("Tổng số ô kệ", counts["racks"]), ("Ô có hàng", counts["used"]),
               ("Ô còn trống", counts["free"]), ("Nhiệm vụ hoàn thành", sum(j["status"] == "DONE" for j in tasks)),
               ("Quãng đường AGV", f'{data["robot"]["distance"]:.2f} m'),
               ("Thời gian mô phỏng", f'{data["robot"]["sim_seconds"]:.1f} s')]
    cards = "".join(f'<div class="card"><small>{h(k)}</small><strong>{h(v)}</strong></div>' for k,v in metrics)
    task_table = table(["Mã", "Loại", "SKU", "Ô kệ", "Trạng thái", "T. gian (s)", "Đường (m)"],
                       [[j[k] for k in ("task_id", "action", "sku", "rack", "status", "sim_seconds", "distance")] for j in tasks])
    inventory_table = table(["Hàng", "Cột", "SKU", "Tên hàng", "Đặt trước"],
                            [[r[k] for k in ("row", "col", "sku", "product", "reserved")] for r in inventory])
    event_table = table(["Thời gian", "Loại", "Mã nhiệm vụ", "Chi tiết"],
                        [[e.get(k, "") for k in ("time", "type", "task_id", "details")] for e in data["events"]])
    html = f'''<!DOCTYPE html><html lang="vi"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>SCADA - Báo cáo kho thông minh</title>
<style>*{{box-sizing:border-box}}body{{margin:0;font-family:Segoe UI,Arial,sans-serif;background:#0b1220;color:#e5edf7}}main{{max-width:1300px;margin:auto;padding:38px}}h1{{font-size:30px;margin-bottom:6px}}h2{{margin-top:35px;font-size:20px}}.sub{{color:#99a9bd}}.cards{{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:14px;margin-top:25px}}.card{{border:1px solid #283b51;background:#142236;border-radius:12px;padding:20px}}.card small{{display:block;color:#9fb4cc;margin-bottom:12px}}.card strong{{font-size:26px;color:#59d4cb}}.scroll{{overflow-x:auto;border:1px solid #283b51;border-radius:12px}}table{{width:100%;border-collapse:collapse;min-width:670px}}th{{background:#172a41;text-align:left;color:#70c9e4}}th,td{{padding:11px 13px;border-bottom:1px solid #283b51;font-size:13px}}tr:nth-child(even){{background:#101d2d}}.footer{{margin-top:40px;color:#91a1b7;font-size:12px}}@media print{{body{{background:white;color:black}}.card{{background:white;color:black}}.card strong{{color:#165e68}}th{{color:black}}.sub,.footer{{color:#444}}}}</style></head><body><main>
<h1>SMART WAREHOUSE <span style="color:#35c2d3">/ SCADA</span></h1><div class="sub">Báo cáo tự động • Ngày xuất: {h(data["created"])} • Chế độ: SIMULATION (không phải dữ liệu phần cứng thật)</div>
<div class="cards">{cards}</div><h2>01 / Lịch sử nhiệm vụ</h2><div class="scroll">{task_table}</div>
<h2>02 / Danh sách ô kho</h2><div class="scroll">{inventory_table}</div>
<h2>03 / Nhật ký hệ thống</h2><div class="scroll">{event_table}</div>
<div class="footer">Smart Warehouse SCADA - Đồ án AS/RS + Robot Mecanum. Tự động tổng hợp từ trạng thái mô phỏng.</div></main></body></html>'''
    destination = Path(path)
    destination.write_text(html, encoding="utf-8")
    return destination
