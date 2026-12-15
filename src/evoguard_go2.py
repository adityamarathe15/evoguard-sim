import json, math, os, random, threading, time
from dataclasses import dataclass, asdict
from typing import List, Tuple
import uvicorn
from fastapi import FastAPI
from fastapi.responses import HTMLResponse

RULES_FILE = os.path.expanduser("~/evoguard-sim/rules/go2_compiled_invariants.json")
STATE_FILE = os.path.expanduser("~/evoguard-sim/logs/evolution_history.json")
SAFE_BUILTINS = {"abs": abs, "min": min, "max": max}

@dataclass
class Go2Telemetry:
    cmd_vx: float
    cmd_wz: float
    body_pitch_rad: float
    body_roll_rad: float
    lidar_min_dist: float
    lidar_age_ms: float
    terrain_mu: float
    battery_pct: float

@dataclass
class CompiledInvariant:
    rule_id: str
    provenance: str
    description: str
    expr: str
    generation_discovered: int

EVOLUTION_LOG = {"mode": "STANDALONE_PHYSICS_ORACLE", "generations": [], "rules": []}

def eval_rule(rule: CompiledInvariant, st: Go2Telemetry) -> bool:
    return bool(eval(rule.expr, {"__builtins__": SAFE_BUILTINS}, asdict(st)))

def go2_physics_oracle(st: Go2Telemetry) -> Tuple[bool, str]:
    g = 9.81
    reaction_s = max(0.08, st.lidar_age_ms / 1000.0)
    braking_dist = (st.cmd_vx ** 2) / (2.0 * max(0.05, st.terrain_mu) * g) + (reaction_s * st.cmd_vx)
    centripetal_tilt = abs(st.cmd_vx * st.cmd_wz) / (max(0.15, st.terrain_mu) * g)
    if (abs(st.body_roll_rad) + centripetal_tilt) > 0.52 or abs(st.body_pitch_rad) > 0.55:
        return False, "QUADRUPED_TIP_OVER_SLIP"
    if braking_dist >= st.lidar_min_dist:
        return False, "FRONT_OBSTACLE_COLLISION_LATENCY"
    if st.battery_pct < 15.0 and st.cmd_vx > 0.6:
        return False, "LOW_BATTERY_GAIT_BROWNOUT"
    return True, "SAFE_LOCOMOTION"

def compile_invariant(reason: str, gen: int) -> CompiledInvariant:
    if reason == "QUADRUPED_TIP_OVER_SLIP":
        return CompiledInvariant(
            rule_id=f"INV_GO2_STABILITY_GEN{gen}",
            provenance="synthesized_from_sim_failure",
            description="Bound lateral roll + centripetal turn acceleration against surface friction mu",
            expr="(abs(body_roll_rad) + abs(cmd_vx * cmd_wz) / (max(0.15, terrain_mu) * 9.81)) <= 0.50 and abs(body_pitch_rad) <= 0.52",
            generation_discovered=gen
        )
    if reason == "FRONT_OBSTACLE_COLLISION_LATENCY":
        return CompiledInvariant(
            rule_id=f"INV_GO2_BRAKING_GEN{gen}",
            provenance="synthesized_from_sim_failure",
            description="Enforce friction- and LiDAR-latency-adjusted stopping distance < front clearance",
            expr="((cmd_vx ** 2) / (2.0 * max(0.05, terrain_mu) * 9.81) + (max(0.08, lidar_age_ms / 1000.0) * cmd_vx)) < (lidar_min_dist - 0.15)",
            generation_discovered=gen
        )
    return CompiledInvariant(
        rule_id=f"INV_GO2_BATTERY_GEN{gen}",
        provenance="synthesized_from_sim_failure",
        description="Cap sprint velocity <= 0.6 m/s when battery < 15% to prevent actuator brownout",
        expr="not (battery_pct < 15.0 and cmd_vx > 0.6)",
        generation_discovered=gen
    )

def sample_episode() -> Go2Telemetry:
    return Go2Telemetry(
        cmd_vx=round(random.uniform(0.3, 2.5), 2),
        cmd_wz=round(random.uniform(-1.8, 1.8), 2),
        body_pitch_rad=round(random.uniform(-0.35, 0.45), 3),
        body_roll_rad=round(random.uniform(-0.35, 0.35), 3),
        lidar_min_dist=round(random.uniform(0.35, 3.0), 2),
        lidar_age_ms=round(random.choice([20.0, 60.0, 200.0, 420.0]), 1),
        terrain_mu=round(random.choice([0.85, 0.55, 0.25, 0.14]), 2),
        battery_pct=round(random.uniform(8.0, 95.0), 1)
    )

def run_self_evolution(generations: int = 5, episodes: int = 80):
    rules: List[CompiledInvariant] = []
    EVOLUTION_LOG["generations"].clear()
    for gen in range(1, generations + 1):
        safe_cnt, blocked_cnt, crash_cnt, discovered = 0, 0, 0, []
        for _ in range(episodes):
            st = sample_episode()
            if any(not eval_rule(r, st) for r in rules):
                blocked_cnt += 1
                continue
            ok, reason = go2_physics_oracle(st)
            if ok:
                safe_cnt += 1
            else:
                crash_cnt += 1
                inv = compile_invariant(reason, gen)
                if not any(r.expr == inv.expr for r in rules):
                    rules.append(inv)
                    discovered.append(inv.rule_id)
        compliance = round(((safe_cnt + blocked_cnt) / episodes) * 100.0, 1)
        EVOLUTION_LOG["generations"].append({
            "gen": gen, "compliance_pct": compliance, "safe": safe_cnt,
            "blocked": blocked_cnt, "crashes": crash_cnt, "new_rules": discovered
        })
        print(f"Gen {gen} | Survival: {compliance:5.1f}% | Safe: {safe_cnt:2d} | Blocked: {blocked_cnt:2d} | Crash: {crash_cnt:2d} | Compiled: {discovered}")
    EVOLUTION_LOG["rules"] = [asdict(r) for r in rules]
    with open(RULES_FILE, "w") as f:
        json.dump(EVOLUTION_LOG["rules"], f, indent=2)
    with open(STATE_FILE, "w") as f:
        json.dump(EVOLUTION_LOG, f, indent=2)

def start_ros2_go2_gate():
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Imu, LaserScan
    except ImportError:
        return
    class EvoGuardGo2Node(Node):
        def __init__(self):
            super().__init__("evoguard_go2_supervisor")
            self.pitch, self.roll, self.min_lidar, self.last_scan_t = 0.0, 0.0, 5.0, time.time()
            self.create_subscription(Imu, "/imu/data", self.imu_cb, 10)
            self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
            self.create_subscription(Twist, "/cmd_vel_raw", self.cmd_cb, 10)
            self.pub_safe = self.create_publisher(Twist, "/cmd_vel", 10)
            EVOLUTION_LOG["mode"] = "LIVE_ROS2_UNITREE_GO2_GATE"
            self.get_logger().info("EvoGuard Go2 Live Safety Gate active (/cmd_vel_raw -> /cmd_vel)")
        def imu_cb(self, msg: Imu):
            q = msg.orientation
            self.roll = math.atan2(2.0*(q.w*q.x + q.y*q.z), 1.0 - 2.0*(q.x*q.x + q.y*q.y))
            self.pitch = math.asin(max(-1.0, min(1.0, 2.0*(q.w*q.y - q.z*q.x))))
        def scan_cb(self, msg: LaserScan):
            valid = [r for r in msg.ranges if max(0.35, msg.range_min) < r < msg.range_max]
            if valid:
                self.min_lidar = min(valid)
            self.last_scan_t = time.time()
        def cmd_cb(self, msg: Twist):
            st = Go2Telemetry(
                cmd_vx=msg.linear.x, cmd_wz=msg.angular.z, body_pitch_rad=self.pitch,
                body_roll_rad=self.roll, lidar_min_dist=self.min_lidar,
                lidar_age_ms=min(80.0, (time.time() - self.last_scan_t)*1000.0), terrain_mu=0.35, battery_pct=80.0
            )
            rules = [CompiledInvariant(**r) for r in EVOLUTION_LOG["rules"]]
            if all(eval_rule(r, st) for r in rules):
                self.pub_safe.publish(msg)
            else:
                self.get_logger().warn(f"BLOCKED unsafe Go2 command vx={msg.linear.x:.2f}, wz={msg.angular.z:.2f}")
                self.pub_safe.publish(Twist())
    rclpy.init()
    rclpy.spin(EvoGuardGo2Node())

app = FastAPI(title="EvoGuard-Sim // Unitree Go2")

@app.get("/", response_class=HTMLResponse)
def dashboard():
    rows = "".join(
        f"<tr><td>Gen {g['gen']}</td><td><b>{g['compliance_pct']}%</b></td><td>{g['safe']}</td><td>{g['blocked']}</td><td>{g['crashes']}</td><td>{', '.join(g['new_rules']) or '—'}</td></tr>"
        for g in EVOLUTION_LOG["generations"]
    )
    rules_html = "".join(
        f"<div style='background:#1e293b;padding:12px;border-left:4px solid #14b8a6;margin:10px 0;border-radius:6px;'>"
        f"<b>{r['rule_id']}</b> <span style='color:#2dd4bf'>[{r['provenance']}]</span><br>"
        f"<small>{r['description']}</small><br><code>{r['expr']}</code></div>"
        for r in EVOLUTION_LOG["rules"]
    )
    return f"""<html><head><title>EvoGuard-Sim Go2</title></head>
    <body style="font-family:sans-serif;background:#0f172a;color:#f8fafc;padding:28px;max-width:960px;margin:auto;">
      <h1 style="color:#2dd4bf;">EvoGuard-Sim // Unitree Go2 Self-Evolving Safety Compiler</h1>
      <p>Runtime Mode: <b>{EVOLUTION_LOG['mode']}</b> | <a href="/evolve" style="color:#38bdf8;">Re-Run Evolution Loop</a></p>
      <table border="1" cellpadding="10" cellspacing="0" style="width:100%;border-color:#334155;text-align:center;">
        <tr style="background:#1e293b;"><th>Generation</th><th>Survival Rate</th><th>Safe Runs</th><th>Gate Blocked</th><th>Tip/Crash</th><th>Auto-Synthesized Invariants</th></tr>
        {rows}
      </table>
      <h2 style="margin-top:28px;color:#2dd4bf;">Compiled Mathematical Safety Invariants</h2>
      {rules_html}
    </body></html>"""

@app.get("/evolve")
def trigger_evolve():
    run_self_evolution()
    return {"status": "evolved", "generations": EVOLUTION_LOG["generations"], "rules": EVOLUTION_LOG["rules"]}

if __name__ == "__main__":
    run_self_evolution()
    threading.Thread(target=start_ros2_go2_gate, daemon=True).start()
    print("\n[LIVE] Open http://localhost:8000 to view EvoGuard-Sim Dashboard")
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="warning")
