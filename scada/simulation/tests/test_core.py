import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from warehouse_scada.core import (RobotConfig, Warehouse, Simulation,
                                  mecanum_inverse, mecanum_forward, astar, select_approach)
from warehouse_scada.reports import export_excel, export_html


class TestRobotAndWarehouse(unittest.TestCase):
    def setUp(self):
        self.cfg = RobotConfig()
        self.wh = Warehouse.demo()

    def test_vehicle_defaults(self):
        self.assertAlmostEqual(self.cfg.radius, 0.0394)
        self.assertAlmostEqual(self.cfg.half_wheelbase + self.cfg.half_track, .175)
        self.assertEqual(self.cfg.counts_per_wheel_revolution, 1320)
        self.assertEqual(self.cfg.ticks_per_meter, 5173.75)

    def test_kinematic_inverse_forward(self):
        for vx, vy, wz in ((.1, 0, 0), (0, .08, 0), (0, 0, .4), (.12,-.07,.25)):
            wheels = mecanum_inverse(vx, vy, wz, self.cfg)
            result = mecanum_forward(wheels, self.cfg)
            for expected, actual in zip((vx, vy, wz), result):
                self.assertAlmostEqual(expected, actual, places=8)

    def test_default_path(self):
        source=self.wh.find("home")
        goal=self.wh.find("inbound")
        self.assertTrue(astar(self.wh,self.cfg,source,goal))
        rack=next(rc for rc in self.wh.racks() if not self.wh.cell(rc).sku)
        approach,path=select_approach(self.wh,self.cfg,goal,rack)
        self.assertIsNotNone(approach)
        self.assertTrue(path)
        for rc in path:
            self.assertTrue(self.wh.walkable(rc,self.cfg))

    def test_collision_inflation(self):
        self.assertFalse(self.wh.walkable(self.wh.racks()[0],self.cfg))
        r,c=self.wh.racks()[0]
        self.assertFalse(self.wh.walkable((r,c-1),self.cfg))

    def test_inventory_reservation(self):
        sim=Simulation()
        jobs=sim.queue_inbound("sku-99","Thùng 99",2)
        self.assertEqual(len(jobs),2)
        self.assertNotEqual(jobs[0].rack,jobs[1].rack)
        self.assertTrue(all(sim.wh.cell(j.rack).reserved_by==j.task_id for j in jobs))
        sim.cancel(jobs[0].task_id)
        self.assertEqual(sim.wh.cell(jobs[0].rack).reserved_by,"")

    def test_outbound_reservation(self):
        sim=Simulation()
        jobs=sim.queue_outbound("SKU-002",1)
        self.assertEqual(len(jobs),1)
        self.assertEqual(sim.wh.cell(jobs[0].rack).sku,"SKU-002")
        with self.assertRaises(ValueError):sim.queue_outbound("NO-SUCH-SKU",1)

    def test_complete_inbound(self):
        sim=Simulation()
        job=sim.queue_inbound("SKU-TEST","Kiện kiểm thử")[0]
        for _ in range(7000):
            sim.tick()
            if job.status=="DONE":break
        self.assertEqual(job.status,"DONE",sim.message)
        self.assertEqual(sim.wh.cell(job.rack).sku,"SKU-TEST")
        self.assertFalse(sim.wh.cell(job.rack).reserved_by)
        self.assertGreater(job.distance_m,0)

    def test_complete_outbound(self):
        sim=Simulation()
        job=sim.queue_outbound("SKU-002")[0]
        for _ in range(7000):
            sim.tick()
            if job.status=="DONE":break
        self.assertEqual(job.status,"DONE",sim.message)
        self.assertEqual(sim.wh.cell(job.rack).sku,"")


    def test_fifo_two_inbounds_complete(self):
        sim=Simulation()
        jobs=sim.queue_inbound("SKU-QUEUE","Queue item",2)
        for _ in range(12000):
            sim.tick()
            if all(job.status=="DONE" for job in jobs):break
        self.assertTrue(all(job.status=="DONE" for job in jobs),
                        [(j.task_id,j.status) for j in jobs])
        self.assertNotEqual(jobs[0].rack,jobs[1].rack)
        self.assertEqual(sum(sim.wh.cell(j.rack).sku=="SKU-QUEUE" for j in jobs),2)

    def test_manual_mecanum_odometry(self):
        sim=Simulation()
        x0=sim.pose.x
        sim.manual=(0.12,0,0)
        for _ in range(30):sim.tick()
        self.assertGreater(sim.pose.x,x0)
        self.assertGreater(sum(abs(v) for v in sim.encoders),0)
        self.assertGreater(sim.odom.x,x0)

    def test_save_load_and_reports(self):
        sim=Simulation(); sim.queue_inbound("ABC","Product")
        with TemporaryDirectory() as tmp:
            pj=Path(tmp)/"warehouse.json"
            sim.save(pj)
            restored=Simulation.load(pj)
            self.assertEqual(restored.wh.cols,sim.wh.cols)
            self.assertEqual(restored.cfg.radius,.0394)
            self.assertEqual(restored.jobs[0].status,"CANCELLED")
            xlsx=export_excel(restored,Path(tmp)/"report.xlsx")
            html=export_html(restored,Path(tmp)/"report.html")
            self.assertGreater(xlsx.stat().st_size,1000)
            self.assertIn("SMART WAREHOUSE",html.read_text(encoding="utf-8"))

if __name__=="__main__":unittest.main()
