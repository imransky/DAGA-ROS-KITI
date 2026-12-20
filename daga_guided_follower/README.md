# daga_guided_follower (v0.3.6, Option A)

**বাংলা সারাংশ।** এই package-এ Jetson পুরো path follower হিসেবে কাজ করে, ArduRover **GUIDED** mode-এ। নিয়ম একটাই: **global planner ও replanner শুধু DAGA (MATLAB, ল্যাপটপে), local planner শুধু DWA (ROS `dwa_local_planner`)।** A*, Navfn, pure pursuit বা অন্য কোনো planning algorithm এই stack-এ চলে না। Pixhawk-এ EKF3 (GPS + IMU + compass fusion) আর speed / turn-rate loop আগের মতোই থাকে; Jetson MAVROS থেকে শুধু পড়ে আর গতি ও ঘোরার হার পাঠায়। `daga_navigation` আর MATLAB-এর কোনো ফাইল বদলানো হয়নি; DAGA v2.2-এর topic আর payload একই আছে। `daga_simulation`-এ শুধু একটা জিনিস বদলানো হয়েছে, ২০২৬-১২-১৬ তারিখে ব্যবহারকারীর অনুমতিতে: Gazebo-তে দেয়াল কোথায় বসবে (section 13)। ২০২৬-১২-১৫ সন্ধ্যায় পুরো stack VM-এ simulation-এ চালানো হয়েছে (headless আর Gazebo + SITL, mock route দিয়ে); ধরা পড়া ৭টা সমস্যা এই package-এর ভেতরেই ঠিক করা হয়েছে (section 9)। **v0.3.0 (২০২৬-১২-১৬):** আসল MATLAB DAGA দিয়ে প্রথম test-এ দেখা গেছে দেয়াল ঘেঁষা কোণায় DWA আটকে reroute চায়। এখন (১) DWA দেয়াল ঘেঁষা কোণা নিজে ঘুরে পার হয়, (২) মাঝের কোনো waypoint-এর ওপর বাধা থাকলে সেটা বাদ দিয়ে পরেরটায় যায় (`WP_SKIPPED`), (৩) goal-এর ওপর বাধা থাকলে পাশে থেমে `GOAL_REACHED ... note=stopped_beside_blocked_goal` দেয়। এগুলো আজকের আসল DAGA route আবার চালিয়ে simulation-এ যাচাই করা (section 11); আসল KITI-তে এখনো যাচাই হয়নি। **২০২৬-১২-১৬ সকালে আসল MATLAB DAGA দিয়ে বাধা ছাড়া ৩টা test (Gazebo + SITL) তিনটাই `GOAL_REACHED`, একবারও reroute লাগেনি** (section 12.1); বাধা রাখা test দুটোও (`obstacle_at:=wp:3`, `obstacle_at:=goal`) একই দিন ০৯:১৩ আর ০৯:১৮-তে আসল MATLAB দিয়ে v0.3.1-এ পাস করেছে, reroute ছাড়া (section 12.6)। **v0.3.1 (২০২৬-১২-১৬):** DAGA-র lat/lon থেকে Pixhawk-এর EKF frame-এর মিটারে বদলানোয় এখন Pixhawk (ArduPilot) নিজে যে সূত্র ব্যবহার করে সেটাই বসানো (`latlon_model: ardupilot`, section 12)। আগের WGS84 সূত্রে উত্তর-দক্ষিণে ০.৫১ % কম মিটার আসত, অর্থাৎ আসল KITI-তে প্রতি ১০০ মিটারে প্রায় ০.৫ মিটার ভুল জায়গা। এই বদল unit test, সংযোগ পরীক্ষা আর সকালের ৩টা test-এর record দিয়ে মেলানো, আর বাধা রাখা দুটো test-এ Gazebo + SITL-এ চলেছে: GPS fix আর local pose ০.০১ মিটারে মিলেছে (section 12.6)। cell (23,28)-এর কোণা v0.3.1-এ route replay করে পরীক্ষা করা হয়েছে (section 12.7): Gazebo ছাড়া ৬ বারের ৬ বারই সহজে পার হয়েছে; Gazebo + SITL-এ reroute ছাড়াই পার হয়েছে, কিন্তু দেয়াল ঘেঁষে কয়েক সেকেন্ড থেমে, অর্থাৎ simulation-এ এই কোণাটা তখন আগের চেয়ে কঠিন ছিল। **v0.3.2 (২০২৬-১২-১৬):** এর কারণ ছিল simulation-এর দেয়াল, যা DAGA-র lat/lon থেকে ০.২৫ মিটার পর্যন্ত সরে বসানো ছিল। ব্যবহারকারীর সিদ্ধান্তে দেয়ালগুলো এখন Pixhawk-এর সূত্রে বসানো (`daga_simulation`-এর ৫টা ফাইল, backup রাখা আছে; section 13): দেয়াল, DAGA-র waypoint আর rover-এর GPS এখন simulation-এও আসল মাঠের মতো মেলে, আর DAGA-র route দেয়ালের কোণা শুধু ছুঁয়ে যায়, ভেতরে ঢোকে না। এটা launch ছাড়া হিসাব আর test দিয়ে যাচাই করা, আর ব্যবহারকারীর অনুমতিতে নতুন দেয়ালে Gazebo + SITL-এ একবার চালানো হয়েছে (১১:৪৯, section 13.7): Gazebo নতুন দেয়াল ঠিক জায়গায় load করেছে, `GOAL_REACHED` ০.৩৫ মিটার, reroute লাগেনি, আর cell (23,28)-এর কোণায় এবার `ROUTE_BLOCKED` আসেনি। এটা একটা মাত্র run, আসল MATLAB ছাড়া (route replay)। এরপর ব্যবহারকারী নতুন দেয়ালে আসল MATLAB DAGA দিয়ে ৪টা test চালিয়েছেন (১২:০২ থেকে ১২:৩১, section 13.8): বাধা ছাড়া ১টা, waypoint 3-এ বাধা ২টা, goal-এ বাধা ১টা; ৪টাই `GOAL_REACHED`, reroute লাগেনি। **v0.3.3 (2026-12-16, section 14):** `rover_model:=kiti` দিলে simulation-এর rover-টা Gazebo আর RViz দুই জায়গাতেই আসল KITI-র চেহারায় দেখা যায় (ব্যবহারকারীর দেওয়া STL-এর ১৭টা অংশ জোড়া দিয়ে বানানো `urdf/kiti_look.urdf`; চাকা, LiDAR আর flag-এর দণ্ড cylinder দিয়ে আঁকা)। এটা শুধু চেহারার বদল: ভর, চাকা, ধাক্কার আকার, LiDAR, IMU আর ArduPilot plugin আগের মতোই আছে, spawner প্রতিবার সেটা মিলিয়ে দেখে, আর navigation-এর কোনো হিসাব এই ছবির উপর নির্ভর করে না। `rover_model` না দিলে launch হুবহু v0.3.2-এর মতো চলে। নতুন চেহারাটা launch ছাড়া যাচাই করা (unit test, আসল URDF parser, চার দিক থেকে আঁকা ছবি), আর ১৫:০৪-এ ব্যবহারকারীর অনুমতিতে Gazebo আর RViz-এ একবার চালানো হয়েছে (section 15.6): দুই জায়গাতেই চেহারা ঠিকমতো এসেছে। **v0.3.4 (2026-12-16, section 15):** ব্যবহারকারীর সিদ্ধান্তে রোবটের মাপ এখন STL থেকে নেওয়া (রোবটটা এই ফাইল থেকেই 3D print করা): `footprint.yaml`-এ দৈর্ঘ্য ০.৬৪০ মিটার (bumper থেকে bumper) আর প্রস্থ ০.৫৫৮ মিটার (চাকার বাইরের দিক পর্যন্ত), আগে ছিল ০.৭১১ x ০.৫০৮ মিটার। এই আয়তটা শুধু collision monitor ব্যবহার করে। DWA আর costmap-এর ০.৫৫ মিটারের বৃত্ত বদলায়নি, তাই DWA আগের পথেই চলে; পাশে চাকা থেকে বাধার ফাঁক এখন প্রায় ০.২৭ মিটার (আগে ০.৩০), আর monitor পাশের বাধায় ২.৫ সেমি আগে গতি অর্ধেক করে। নতুন মাপে ১২৫টা unit test আর glue check পাস; Gazebo + SITL-এ নতুন মাপে একটা run হয়েছে (১৫:০৪, route replay, MATLAB ছাড়া): `GOAL_REACHED` ০.৩৪ মিটার, reroute লাগেনি, simulation আসল সময়ের ০.৫৭ গুণ গতিতে চলেছে (Gazebo আর RViz দুটো window খোলা)। আসল MATLAB দিয়ে আর আসল রোবটে নতুন মাপে এখনো চালানো হয়নি, আর চাকার চওড়া (৪.৫ সেমি) অনুমান করা। **সাবধান:** আগের launch-এর ArduRover window খোলা থেকে গেলে নতুন launch পুরনো Pixhawk-এর সাথে যুক্ত হয় আর রোবট ভুল দিকে যায় (section 15.7)। **v0.3.5 (2026-12-16, section 16):** ব্যবহারকারীর দেওয়া KITI logo (`kiti_description/Kiti-Logo.png`) এখন `rover_model:=kiti`-র চেহারায় body-র দুই পাশের ঠিক মাঝখানে বসানো: logo-টা ১৬ x ৮ সেমি, পেছনে কোনো রং নেই (logo-র ফাইল যেখানে স্বচ্ছ সেখানে কিছুই বসানো হয়নি, তাই body-র নিজের রং দেখা যায়, শুধু logo-টাই থাকে), দেয়াল থেকে ২ মিমি বাইরে, দেয়ালের বাঁক ধরে, আর দুই পাশ থেকেই সোজা পড়া যায় (উল্টা নয়)। প্রথমে এটা সাদা পেছনসহ ৩৬ x ১৮ সেমি ছিল; ব্যবহারকারীর কথায় (১৫:৪৯) অর্ধেক মাপে আর পেছনের রং ছাড়া করা হয়েছে। এটাও শুধু চেহারা: logo-র কোনো ভর নেই, ধাক্কা লাগে না, LiDAR দেখে না, আর navigation-এর কোনো হিসাব বদলায়নি। logo-র ফাইল তিনটা এই package-এর `meshes/` ফোল্ডারে; `kiti_description`-এর কোনো ফাইল বদলানো হয়নি। launch ছাড়া যাচাই করা (unit test, Gazebo আর RViz-এর নিজের library দিয়ে ফাইল পড়া, আঁকা ছবি), আর ১৬:১৭-তে ব্যবহারকারীর অনুমতিতে Gazebo আর RViz-এ একবার চালানো হয়েছে (section 16.5): দুই জায়গাতেই logo দুই পাশে সোজা এসেছে, পেছনে কোনো রং নেই। Gazebo-তে উপর থেকে দেখলে LiDAR-এর নীল রশ্মি logo-র নিচের অংশ ঢেকে দেয় (section 16.6)। **v0.3.6 (2026-12-16, section 17):** ব্যবহারকারীর দুটো ছবি (`One.3.24.jpg`, `Figure 1.jpg`) দেখে চেহারার রং মেলানো হয়েছে: body-র নিচের দিকে চারপাশে নীল পট্টি (সামনে bumper থেকে নিচের light পর্যন্ত, দুই পাশে চাকার খাঁজের উপরে ফিতা), সামনের নিচের দুটো গাঢ় light, bumper body-র মতো ধূসর, নীল রং ছবি থেকে মাপা, আর logo ধূসর অংশের মাঝখানে (৫ সেমি উপরে)। পেছনের দিক কোনো ছবিতে নেই, সামনের মতো নীল ধরে নেওয়া। ৬টা চাকা এখন honeycomb টায়ার (দুই পাশে দুই সারি গোল ছিদ্র, সাথে hub), মাপ আগের মতোই (ব্যাসার্ধ ০.০৭৬৮ মিটার, চওড়া ০.০৪৫ মিটার), তাই `footprint.yaml` বদলায়নি। এগুলোও শুধু চেহারা। launch ছাড়া যাচাই করা (১৬৬টা unit test, Gazebo-র নিজের reader, আঁকা ছবি); **Gazebo আর RViz-এ নতুন রং আর চাকা এখনো চালানো হয়নি।**

**Status (2026-12-16, v0.3.6).** Built, 166 unit tests pass, the plugin loads. **v0.3.6 changes only the KITI look (section 17): colours as in the user's two pictures (a blue band round the lower body, dark lower front lights, grey bumpers, the logo in the middle of the grey wall) and honeycomb wheels of the old size. Checked without a launch only: not yet seen in Gazebo or RViz.** **v0.3.5 adds the KITI logo to both side walls of the KITI look (section 16): 16 x 8 cm, no background (only the drawn pieces of the logo exist, the body shows between them), display only; checked without a launch and seen in Gazebo and RViz in one run on 2026-12-16 16:17 (section 16.5).** **v0.3.3 added only a look: `rover_model:=kiti` draws the simulated rover as the real KITI in Gazebo and RViz (section 14); v0.3.4 sets the body rectangle of the collision monitor to the robot as built, 0.640 x 0.558 m from the STL parts (section 15, the user's decision); DWA's circle of 0.55 m is unchanged. One Gazebo + SITL run with the look, both windows and the new rectangle was made on 2026-12-16 15:04 (section 15.6, a route replay without MATLAB): the look appears in Gazebo and RViz, `GOAL_REACHED` 0.34 m, no reroute, simulation at 0.57 x real time. Every other run reported below used the 0.711 x 0.508 m rectangle in the collision monitor; no real-MATLAB run with the new rectangle yet.** v0.2.1 ran in simulation with the mock MATLAB bridge (section 9) and, on the evening of 2026-12-15, with real MATLAB DAGA in Gazebo + SITL (the user's tests): there DWA stalled at wall corners and asked DAGA for reroutes. **v0.3.0 changes how the DAGA route is handed to DWA (section 11)** and was checked by replaying the real DAGA routes of those tests, headless and in Gazebo + SITL. On the morning of 2026-12-16 the user ran v0.3.0 with real MATLAB DAGA in Gazebo + SITL: 3 routes without an obstacle, 3 x `GOAL_REACHED`, 0 reroutes (section 12.1). **v0.3.1 changes only the lat/lon to metres conversion (section 12).** The same morning the user ran v0.3.1 with real MATLAB DAGA and an obstacle: on waypoint 3 (`WP_SKIPPED 3/6`, `GOAL_REACHED`) and on the goal (`GOAL_REACHED ... note=stopped_beside_blocked_goal`), both without a reroute (section 12.6). The wall corner at cell (23,28) was then checked with v0.3.1 by replaying the DAGA routes (section 12.7): passed in every run without a reroute, but in Gazebo + SITL only after a pause beside the wall. **v0.3.2 puts the simulated walls where the Pixhawk's conversion places their DAGA lat/lon (the user's decision; a change in `daga_simulation`, section 13); checked without a launch and by one Gazebo + SITL replay of the corner route on the new walls (section 13.7: `GOAL_REACHED`, 0 reroutes, no `ROUTE_BLOCKED` at the corner).** The user then ran 4 missions with real MATLAB DAGA on the new walls (section 13.8): 4 x `GOAL_REACHED`, 0 reroutes. **Not done yet: an obstacle that needs a DAGA reroute with v0.3.x, and the real KITI.** A replay is not a DAGA run, so the numbers of section 11 are checks of this package, not DAGA validation results.

## 1. Rule of this package: only DAGA + DWA

| Job | Who does it | Is it a planning algorithm? |
|---|---|---|
| Global route, and every new route after a block | **DAGA** in MATLAB (unchanged) | yes, the algorithm under validation |
| Local driving and obstacle avoidance | **DWA**, stock ROS `dwa_local_planner` | yes, the only local planner |
| Hand the DAGA route to move_base | `DagaPathPlanner` plugin | no: returns the plan it received from the supervisor; computes no path, reads no costmap |
| Decide when to ask DAGA for a reroute, DAGA topics, EKF origin, goal reached | `guided_nav_supervisor.py` | no: fixed threshold rules |
| Choose which stretch of the DAGA route DWA gets now (v0.3.0, section 11) | `guided_nav_supervisor.py` | no search and no path of its own; but it does move single route points out of a keep-out distance, **state this in the thesis** (section 11.2) |
| Last safety check of the DWA command | `collision_monitor.py` | no: only scales the speed down or stops; never steers |
| Send the command to the Pixhawk, publish TF | `mavros_bridge.py` | no |
| Obstacle map from the LiDAR | `costmap_2d` (obstacle + inflation layer) | no: a sensor map |

move_base settings that enforce this: the only global planner plugin is `DagaPathPlanner`, which plans nothing (`planner_frequency: 2.0` only makes move_base fetch the newest stretch of the DAGA route from it twice a second), recovery is only "clear the obstacle layer" (no rotate recovery, no backing up), `oscillation_timeout: 0`. `test/test_nav.py` contains guard tests that fail if another planner or recovery is configured.

**Note for the thesis.** Stock ROS DWA scores each sampled trajectory with two distance grids (`path_distance_bias`, `goal_distance_bias`). ROS computes these grids inside the local window with a breadth-first wavefront (`base_local_planner/map_grid`). This is part of the published DWA implementation, not a separate planner in this package, but it should be stated when the method is described.

## 2. How it works

```
MATLAB DAGA ── /daga/initial/route, /daga/reroute/route ──► guided_nav (supervisor)
   lat/lon ─► local ENU with the Pixhawk EKF origin ─► /guided_nav/plan (nav_msgs/Path, frame map)
        ─► move_base: DagaPathPlanner acknowledges the route ─► goal = end of the DAGA route
RPLIDAR /scan ─► scan_prefilter ─► /scan_nav ─► local costmap (rolling 8 x 8 m, 0.05 m)
move_base: dwa_local_planner ─► /guided_nav/cmd_vel_raw
        ─► collision_monitor ─► /guided_nav/cmd_vel_safe
        ─► mavros_bridge (20 Hz, only while the supervisor allows driving)
        ─► /mavros/setpoint_raw/local  FRAME_BODY_NED, velocity.x = v, yaw_rate = w ─► Pixhawk GUIDED
```

Two levels only:

1. **DWA** follows the DAGA route and passes an obstacle if the costmap leaves room.
2. If DWA cannot pass, the rover stops and the supervisor sends the normal **DAGA reroute request** (v2.2 payload). MATLAB answers when it is ready; the rover waits at standstill. move_base never calls MATLAB by itself. The request has 8 values when a costmap obstacle lies on the route ahead (that obstacle is reported), and 5 values when none does (DAGA then replans on its static map; `daga_ros_reroute_server_integrated.m` accepts both).

| Situation | What happens |
|---|---|
| free route | DWA follows the DAGA route, up to 0.5 m/s (0.14 m largest cross-track error on the 54.8 m test route) |
| obstacle near the route | DWA steers around it inside the local costmap (a 0.6 m box on the route: about 14 to 19 s, no reroute) |
| route 0.5 m beside a wall, or cutting a wall corner (v0.3.0) | DWA gets the route points moved out of the keep-out distance and drives round the corner itself, no reroute (section 11) |
| obstacle on an intermediate waypoint (v0.3.0) | DWA goes round it; the waypoint is logged `WP_SKIPPED k/N` and the rover goes on to the next one; `skipped_wp=k` in the goal status |
| R1: no free way past an obstacle in the costmap, or at least 2 lethal cells within 0.35 m of the route line, 0.3 to 3 m ahead, for 2 s, and (move_base aborted, or the rover has stood still for 3 s) | stop, DAGA reroute request |
| R2: less than 0.3 m of progress in 12 s while move_base is driving | stop, DAGA reroute request |
| R3: 3 move_base aborts without progress. R4: more than 4 m off the route | stop, DAGA reroute request |
| after a new route | no new request for 10 s; one request at a time; no answer in 90 s gives `FAILED` |
| stuck guard: a 4th request while the rover is still within 0.5 m of where it asked the last 3 times | no request; `FAILED`, HOLD (the operator decides) |
| obstacle covering the goal (v0.3.0) | DWA drives to the closest free place beside it on the rover's own side (about 1.0 to 1.2 m from the goal point for a 0.6 m box), HOLD, `GOAL_REACHED ... note=stopped_beside_blocked_goal`, no reroute. `GOAL_BLOCKED` only when DWA cannot get to that place either |
| goal within 0.35 m (or end passed within 0.8 m) | zero speed, HOLD, `GOAL_REACHED` (never disarms) |
| pose, scan or command older than 0.5 s | zero speed until fresh again |
| `/daga_mission_manager`, `/local_avoidance` or `/guided_follower` running | does not drive |
| not armed or not GUIDED | does not drive, timers paused |

ArduRover 4.4.0 has **no `GUID_TIMEOUT` parameter**: a GUIDED speed + turn-rate target older than 3 s makes the firmware stop (`Rover/mode_guided.cpp`). The bridge streams at 20 Hz.

## 3. KITI size and clearance

- Body **since v0.3.4: 0.640 m long x 0.558 m wide** (`config/nav/footprint.yaml`): front bumper 0.326 m ahead of `base_link`, rear bumper 0.314 m behind it, outer faces of the wheels 0.279 m to each side; `base_link` on the centre line above the middle axle. From the STL parts the robot is printed from (section 15). The collision monitor uses this true rectangle. Until v0.3.3 it was 28 x 20 in = 0.711 x 0.508 m (given on 2026-12-15); the measured values and runs in this README up to section 14 were made with that rectangle.
- **The costmaps and DWA use a circle of 0.55 m** (`config/nav/costmap_footprint.yaml`), not the rectangle. Reason, from the simulation of 2026-12-15: stock DWA does not stand still in front of an obstacle, it creeps on until the footprint touches it. A 0.71 m long rectangle then cannot turn (its corners would swing into the obstacle), and this stack never reverses, so the rover was stuck for good and asked for reroutes without end. A circle can turn on the spot wherever it can stand. 0.55 m = 0.429 m (the body's corner circle; 0.437 m with the old rectangle) + 0.10 m (stop margin of the collision monitor) + 0.021 m. The circle was not changed in v0.3.4.
- What this means on the ground: DWA keeps the wheels about **0.27 m away from obstacles at the sides** (0.30 m, 1 ft, with the old 0.508 m width; 0.26 to 0.32 m was measured with that width), at least 0.22 m in front (0.19 m with the old length). In the geometric worst case (a body corner pointing straight at the obstacle) the gap can shrink to about 0.05 to 0.11 m, because the costmap has 0.05 m cells. This happened in the Gazebo wall run, while the rover turned on the spot beside the wall: 0.08 m (section 10). **A passage narrower than 1.10 m counts as closed.** With the body as built DWA's hard limit beside the wheels is 3 cm less than 1 ft; inside 1 ft the collision monitor halves the speed, which is the "soft 1 ft" decision. A full foot as a hard limit needs `robot_radius` 0.59 (section 15.4). A smaller circle is possible only together with a smaller `stop_margin_m` (the circle must be at least 0.429 m + `stop_margin_m`), or with reversing allowed.
- Collision monitor (last check, true body): speed x 0.5 when anything is closer than 0.305 m, stop at 0.10 m.
- **LiDAR mount:** `guided_nav.launch` uses the place of the LiDAR in the 3D model (x 0.196 m ahead of the middle axle, z 0.645 m; since 2026-12-17, the user confirmed it sits there; 0.10 / 0.33 before). Its direction (`lidar_yaw` 0) is not checked on the robot yet.

## 4. Files

| File | Role |
|---|---|
| `src/daga_path_planner.cpp`, `include/…/daga_path_planner.h`, `daga_path_planner_plugin.xml` | nav_core plugin `daga_guided_follower/DagaPathPlanner`: hands the DAGA route to move_base |
| `scripts/guided_nav_supervisor.py` (node `guided_nav`) | DAGA topics, EKF origin, move_base goal, reroute rules, goal status |
| `src/daga_guided_follower/nav_supervisor.py` | the supervisor rules without ROS (unit-tested) |
| `scripts/collision_monitor.py`, `src/…/collision.py` | safety filter on the DWA command |
| `scripts/mavros_bridge.py` | command to `/mavros/setpoint_raw/local`, TF `odom → base_link` |
| `scripts/scan_prefilter.py` | `/scan → /scan_nav` (time stamp fix for Gazebo, optional range limits) |
| `src/…/costgrid.py`, `route.py`, `geo.py` | costmap reader, dense route, lat/lon ↔ metres of the Pixhawk EKF frame (ArduPilot's own conversion since v0.3.1, section 12) |
| `config/nav/*.yaml` | body (`footprint.yaml`), costmap circle (`costmap_footprint.yaml`), costmaps, DWA, move_base, collision monitor, supervisor |
| `launch/guided_nav.launch` | Jetson / hardware |
| `launch/guided_nav_sim.launch` | VM: Gazebo + SITL + MAVROS + this stack |
| `launch/guided_nav_fake.launch` | headless kinematic test (no Gazebo, no SITL) |
| `launch/include/guided_nav_stack.launch` | the common stack, included by the three above |
| `scripts/sim_fake_fcu.py`, `sim_guided_starter.py`, `sim_spawn_obstacle.py`, `src/…/simworld.py` | TEST ONLY helpers |
| `test/test_nav.py`, `test/test_follower.py` | unit tests (no ROS master) |
| `urdf/kiti_look.urdf`, `kiti_model.py`, `sim_spawn_kiti_rover.py`, `kiti_*.py`, `launch/include/kiti_model.launch`, `gazebo_kiti.launch`, `config/nav/guided_nav_kiti.rviz`, `test/test_kiti_model.py` | DISPLAY ONLY (v0.3.3, section 14): the simulated rover drawn as the real KITI in Gazebo and RViz |
| `meshes/kiti_logo.png`, `kiti_logo_left.dae`, `kiti_logo_right.dae`, `src/…/kiti_logo.py`, `scripts/kiti_logo_make.py` | DISPLAY ONLY (v0.3.5, section 16): the KITI logo on the two side walls of that picture |
| `meshes/kiti_paint_lower_band.stl`, `src/…/kiti_paint.py`, `scripts/kiti_paint_make.py` | DISPLAY ONLY (v0.3.6, section 17): the blue of the lower band, as paint on the body shell |
| `meshes/kiti_wheel_tire.stl`, `kiti_wheel_holes.stl`, `kiti_wheel_hub.stl`, `src/…/kiti_wheel.py`, `scripts/kiti_wheel_make.py` | DISPLAY ONLY (v0.3.6, section 17): the honeycomb wheels |
| `test/offline_glue_check.py`, `test/load_plugin.cpp` | TEST ONLY: node wiring check and plugin load check |

**Legacy v0.1 (not used by Option A):** `scripts/guided_follower_node.py`, `scripts/offline_follow_test.py`, `src/…/{pure_pursuit,dwa,follower_core,scan}.py`, `launch/guided_follower*.launch`, `config/follower.yaml`. v0.1 used pure pursuit and gap selection, which the "only DAGA + DWA" rule does not allow. It is kept for reference only; do not use it for validation runs. It can be deleted on request.

## 5. Topics

DAGA (unchanged): sub `/daga/initial/route`, `/daga/reroute/route`, `/daga/reroute/matlab_status`, `/daga/initial/goal_check`; pub `/daga/initial/status` (`JETSON_INITIAL_MISSION_READY`, `INITIAL_RECEIVED_<id>_N_<n>`, `INITIAL_UPLOADED_<id>_N_<n>` = route accepted; the name is kept because MATLAB waits for it), `/daga/reroute/request`, `/daga/reroute/jetson_status`.

MAVROS in: `/mavros/local_position/pose`, `/mavros/local_position/odom`, `/mavros/global_position/global`, `/mavros/global_position/gp_origin`, `/mavros/state`. Out: `/mavros/setpoint_raw/local`, `/mavros/set_mode` (HOLD only).

Own: `/guided_nav/goal_status` (latched), `/guided_nav/status` (JSON, 2 Hz), `/guided_nav/events`, `/guided_nav/route`, `/guided_nav/plan`, `/guided_nav/drive`, `/guided_nav/cmd_vel_raw`, `/guided_nav/cmd_vel_safe`, `/collision_monitor/state`, `/move_base/DagaPathPlanner/plan_ack`. The sim launches mirror goal status and events to `/daga_sim/goal_status` and `/daga_sim/events`.

TF: `map → odom` static identity, `odom → base_link` from the Pixhawk EKF pose (z = 0, yaw only), `base_link → <laser frame>` static from the launch arguments.

## 6. Build and checks that need no launch

```bash
cd ~/catkin_ws && catkin_make && source devel/setup.bash
rospack plugins --attrib=plugin nav_core | grep daga      # the plugin is registered
cd ~/catkin_ws/src/daga_guided_follower
python3 -m unittest discover -s test                      # 172 tests
python3 test/offline_glue_check.py                        # 4 cases: free, side, wall, goalbox
roslaunch --nodes daga_guided_follower guided_nav.launch  # lists the nodes, starts nothing
```

Results on the VM, 2026-12-16 (v0.3.6): `catkin_make` exit 0; 166 unit tests OK (88 of the navigation stack, 78 for the KITI look, its footprint, logo, colours and wheels); plugin registered and loaded through pluginlib; all launch files parse; glue check 4 of 4.

The glue check runs the three Python nodes in one process against a fake rospy. move_base, DWA and the costmap are replaced there by a simple stand-in, so it proves the wiring (DAGA topics, origin, plan handshake, reroute request, setpoint format, HOLD) and nothing about how DWA drives.

## 7. Running (each of these only with the user's OK)

Never together with `daga_matlab.launch`, `daga_matlab_avoid.launch` or `guided_follower_sim.launch`.

```bash
# (a) headless kinematic test on a spare ROS master: no Gazebo, no SITL
export ROS_MASTER_URI=http://localhost:11411
roslaunch -p 11411 daga_guided_follower guided_nav_fake.launch

# (b) VM simulation, real MATLAB DAGA (the default)
roslaunch daga_guided_follower guided_nav_sim.launch
roslaunch daga_guided_follower guided_nav_sim.launch spawn_obstacle:=false     # free run
roslaunch daga_guided_follower guided_nav_sim.launch obstacle_at:=goal         # box on the goal: stops beside it
roslaunch daga_guided_follower guided_nav_sim.launch obstacle_at:=wp:3         # box on waypoint 3: WP_SKIPPED
roslaunch daga_guided_follower guided_nav_sim.launch rviz:=true                # costmap, plans
roslaunch daga_guided_follower guided_nav_sim.launch rover_model:=kiti rviz:=true   # drawn as the real KITI (section 14)
roslaunch daga_guided_follower guided_nav_sim.launch obstacle_width_m:=3.0 obstacle_size_m:=0.3   # wall: reroute
roslaunch daga_guided_follower guided_nav_sim.launch gui:=false                # no Gazebo window

# (c) Jetson
roslaunch daga_guided_follower guided_nav.launch start_mavros:=true      # Pixhawk TELEM1 on /dev/ttyTHS1:115200 (KITI wiring)
roslaunch daga_guided_follower guided_nav.launch start_mavros:=true fcu_url:=/dev/ttyACM0:921600   # Pixhawk on USB
```

Then MATLAB, unchanged: `DAGA_initial_mission_ros`, then `daga_ros_reroute_server_integrated`.

**Replaying a DAGA route without MATLAB (TEST ONLY, v0.3.0).** `route_csv:=<file>` on `guided_nav_sim.launch` or `guided_nav_fake.launch` publishes a saved DAGA route (CSV `wp,lat,lon`, for example one written by the mission recorder) on `/daga/initial/route` through `scripts/sim_replay_route.py`. Nothing is planned; a reroute request is answered with `FAILED` (`on_reroute:=fail`), because only MATLAB can replan. The mock bridge is not started then. With `guided_nav_sim.launch` add `nav_params:="{route_origin_timeout_s: 180}"`: the replay sends its route 2 s after the start, SITL has its EKF origin only after 25 to 40 s, and without this the route is rejected (`ROUTE 1 rejected: no EKF origin after 15 s`).

**About the mock.** (a) always uses `mock_matlab_bridge` from `daga_simulation`, and (b) uses it with `mock_matlab:=true`. That mock stands in for MATLAB and computes its routes with its own A* stand-in. It is **not DAGA** and it runs on the test PC, not in the Jetson stack. Use it only to check that the pieces talk to each other. Every validation run must use real MATLAB DAGA (`mock_matlab:=false`, the default of (b)).

Watch: `rostopic echo /guided_nav/goal_status`, `/guided_nav/events`, `/collision_monitor/state`.

## 8. Jetson checklist

- `sudo apt install ros-noetic-navigation` (move_base, costmap_2d, dwa_local_planner, clear_costmap_recovery). The user installs it.
- RPLIDAR driver publishing `sensor_msgs/LaserScan` on `/scan`, frame `laser` (or pass `scan_topic`, `lidar_frame`).
- LiDAR mount: `lidar_x` 0.196, `lidar_z` 0.645 are the defaults (3D model). Check the direction with the rover disarmed: a box 1 m in front must show up in front in RViz, otherwise `lidar_yaw:=3.1416`. If the LiDAR sees parts of the rover, set `scan_min_range_m`.
- Pixhawk: `WP_SPEED` ≥ 0.5 m/s (GUIDED speed limit), `ATC_STR_RAT_MAX` ≥ 57 deg/s (1.0 rad/s), pose telemetry at 10 to 20 Hz (`SR<n>_POSITION`, `SR<n>_EXTRA1`). Since 2026-12-17 `pixhawk_stream_rate.py` asks for 10 Hz by itself when the two streams are slower, and ArduRover saves that; wait for `Pixhawk data rate OK` in the log before arming (`stream_rate_hz:=0` turns it off).
- The operator arms and selects GUIDED after `INITIAL_UPLOADED_<id>`. Nothing in the hardware launch arms or selects GUIDED. RC override must stay available.
- A GCS / heartbeat failsafe (`FS_GCS_ENABLE`) for the case that the Jetson or MAVROS dies.
- Jetson CPU: move_base with a 0.05 m costmap at 10 Hz. Check the load; `controller_frequency` and the costmap size can be lowered.
- Live map (2026-12-17, the user's request): `guided_nav.launch` starts the same read-only page as the simulation, `http://<Jetson IP>:8080`. Copy `daga_simulation` into the Jetson's workspace too (it builds without Gazebo; `python3-pil` and `python3-numpy` draw the DAGA grid). For the Google satellite picture put the key file `~/.daga_google_maps_key` on the Jetson and allow `http://<Jetson IP>:8080/*` for the key; otherwise OpenStreetMap is shown. The device that shows the page needs internet for the background. `live_map:=false` turns it off, `map_id:=` picks the grid. Not yet run on the real robot.
- Mission record (2026-12-17): the simulation's `mission_recorder.py` runs here too and writes to `results/real_robot/missions/` (`missions_dir:=`), apart from the simulation's records; the navigation events are labelled `nav_event` there. `mission_recorder:=false` turns it off.
- `record:=true` (rosbag): make the folder first, `mkdir -p ~/.ros/guided_nav/bags`.

## 9. Simulation checks on the VM (2026-12-15)

All runs: Map 1, mock route from cell [49, 14] to [2, 31] (54.8 m), 0.5 m/s, on a spare ROS master, no windows. **Mock MATLAB bridge in every run: these are checks of the code and the wiring, not DAGA results.**

| Run | Simulator | Result |
|---|---|---|
| free route | kinematic | `GOAL_REACHED`, 112 s, 0 reroutes, 0.47 m smallest gap to the map's obstacles, 0.14 m largest cross-track error |
| 0.6 m box on the route | kinematic | passed by DWA, 0 reroutes, smallest gap 0.28 to 0.30 m |
| 3 m wall across the route | kinematic | stopped, 1 reroute, `GOAL_REACHED`, smallest gap 0.29 m |
| box on the goal | kinematic | `GOAL_BLOCKED` + HOLD, 0 reroutes, stopped 2.8 m before the box |
| 0.6 m box, full route | Gazebo + SITL | `GOAL_REACHED` at 0.34 m, 125 s, 0 reroutes, smallest gap 0.26 m, box passed in 14 s |
| 3 m wall, full route | Gazebo + SITL | `GOAL_REACHED` at 0.33 m, 262 s, **5 reroutes**, **smallest gap 0.08 m**, 4 collision-monitor stops, no contact |
| box on the goal | Gazebo + SITL | `GOAL_BLOCKED` + HOLD, 0 reroutes, stopped 2.8 m before the box |

The Gazebo runs confirm the chain EKF origin, route accepted, arm, GUIDED, plan handed to move_base, DWA command, collision monitor, `/mavros/setpoint_raw/local`, ArduRover GUIDED speed + turn-rate control, goal status, HOLD.

Faults found in these runs and fixed (all inside this package):

1. **Rectangular footprint jammed the rover.** It crept up to 0.12 m from a box, could not turn, and asked for a reroute every 12 s. Fix: DWA and the costmaps use a circle of 0.55 m (section 3).
2. **DWA weights.** With 32 / 20 (and the ROS default 32 / 24) DWA did not leave the route to pass a box. Now `path_distance_bias` 30, `goal_distance_bias` 28.
3. **Gave up 3.8 m before a wall.** The point where the route leaves the costmap window lay inside the marked wall. Fix: obstacles are marked only up to 3 m (`obstacle_range`), the window is 4 m each way.
4. **Route deleted inside DWA** once the rover was 1 m off it (`prune_plan`). Fix: `prune_plan: false`.
5. **Wrong obstacle reported to DAGA** (a map obstacle beside the route). Fix: only an obstacle lying on the route is reported; otherwise the request has 5 values.
6. **Reroute requests without end when stuck.** Fix: stuck guard (section 2).
7. **Crept beside a box for 15 s in Gazebo** at 0.05 to 0.07 m/s; in one of two runs the 12 s no-progress rule then asked for a reroute. Fix: `min_vel_trans` 0.15 m/s (slow phase now about 3 s).

## 10. Known limits and open points

- **With real MATLAB DAGA: 3 routes without an obstacle (v0.3.0, section 12.1) and 2 with one (v0.3.1, section 12.6), all `GOAL_REACHED` without a reroute.** Not yet seen with v0.3.x and real MATLAB: a case where DWA cannot pass and DAGA must reroute. The corner at cell (23,28) with v0.3.1: section 12.7 (replays, with the simulated walls as they were before section 13).
- **The simulated walls were moved on 2026-12-16 (section 13), by up to 0.25 m.** On the new world files: one Gazebo + SITL replay (section 13.7) and 4 runs with real MATLAB DAGA (section 13.8). Simulation results from before that date (sections 9, 11, 12 and the results of `daga_simulation`) were made with the old walls.
- **A wide wall needs several reroutes.** A reroute request carries one obstacle point with radius 1.0 m (v2.2 payload, unchanged). A 3 m wall is wider than that, so a new route can cross the wall again at another place; the Gazebo run needed 5 requests (with the mock). How real DAGA behaves here has to be seen in the MATLAB test.
- **Close to a wall the gap can fall to about 0.1 m.** DWA slides along the wall with about 0.3 m at the side; when it then turns on the spot a body corner swings toward the wall (0.08 m measured in Gazebo, the collision monitor stopped the forward motion 4 times, no contact). A larger circle gives more room (0.65 to 0.70 m: passages under 1.3 to 1.4 m then count as closed). This is the user's decision.
- All numbers were tuned in simulation only (kinematic stand-in and the Gazebo skid-steer model). Expect to tune again on the real KITI: `min_vel_trans`, the two DWA weights, `acc_lim_*`, the circle.
- `min_vel_x` is 0: the rover never reverses. In a dead end it stops and asks DAGA.
- A real RPLIDAR A3 returns nothing below 0.2 m; a very close object can vanish from the scan.
- `AVOID_ENABLE` on the Pixhawk is 0 today. ArduPilot's own simple avoidance would also act in GUIDED (it only stops); turning it on is a Pixhawk parameter change and the user's decision.
- `max_reroutes` is 0 (no cap). Decision A2 is still open. The stuck guard (3 requests from the same spot) is on.
- The Gazebo rover model is 0.60 x 0.56 m; the costmaps and the collision monitor use the real KITI size on purpose.
- SITL needs about 25 s after start before it accepts GUIDED ("Flight mode change failed" until the EKF is ready); `sim_guided_starter.py` retries.

## 11. Version 0.3.0 (2026-12-16): wall corners, blocked waypoint, blocked goal

### 11.1 What went wrong in the tests with real MATLAB DAGA (2026-12-15)

On Map 1 the DAGA route runs 0.5 m beside walls, and at some corners a diagonal step of the route touches the wall corner itself. The costmap keep-out distance is 0.55 m (the circle of section 3). Stock `dwa_local_planner` then has no trajectory, for four reasons found in its source (navigation 1.17) and in the logs:

1. DWA's two distance grids treat every cell within the keep-out distance as a wall. When the end of the plan lies in such a cell, no cell of the grid gets a distance and every trajectory is rejected.
2. The same happens when the rover's own cell is inside a keep-out distance.
3. When the DAGA line itself cannot be reached, leaving it costs more path distance than it gains goal distance: DWA stands and turns on the spot.
4. `acc_lim_theta` 3.2 at 10 Hz lets DWA pick only the measured turn rate +/- 0.32 rad/s, and turns on the spot below 0.3 rad/s are discarded. A rover turning the wrong way on the spot could never pick the other direction.

Each of these ended in the no-progress rule and a DAGA reroute request.

### 11.2 What v0.3.0 does (DWA is still the only local planner, DAGA the only global planner)

| Change | Where | Is anything planned? |
|---|---|---|
| **DWA target.** DWA gets the DAGA route from the rover up to the route point 3 m ahead, not the whole route. If that point cannot be reached in the costmap (same rule as DWA's own grid: 4-neighbour cells below the keep-out cost), the target is, in this order: the nearest reachable cell within 0.6 m of it; the first reachable route point behind the blockage (within 3.6 m); the last reachable route point before it (then the rover waits there, and R1 asks DAGA). | `nav_supervisor.py` `_select_target` | no: a point ON the DAGA route is selected with a reachability test; no path is computed |
| **Route points inside a keep-out distance** (cost above 64, about 0.66 m from a marked cell) are moved, each on its own, to the nearest reachable cell with room, at most 0.7 m. Points in free space stay where DAGA put them. Nothing is moved within 0.8 m of an obstacle that sits ON the route line: going round it is left to DWA. The DAGA route, its waypoints and all records stay as DAGA sent them; only the copy handed to DWA is changed. | `_build_plan` | no search; but it is a change of the line DWA follows, by up to 0.7 m. **Say so when the method is described.** Switch: `shift_plan_points: false` |
| **Obstacle on a waypoint.** A waypoint that the rover passes farther away than 0.75 m while LiDAR-marked cells lie within 0.35 m of it is logged `WP_SKIPPED` instead of `WP_REACHED`. | `step` | no |
| **Obstacle on the goal.** The stop place is the reachable cell closest to the goal among the cells not farther from the rover than the goal (the far side was never seen by the LiDAR). | `_beside_goal` | no |
| **DWA weights while an obstacle is on the route.** `path_distance_bias` / `goal_distance_bias` are 30 / 28 on a free route and 24 / 32 while LiDAR-marked cells sit on the route line within 3 m, set by dynamic reconfigure (`DWA_WEIGHTS ...` in the events). With 30 / 28 all the time DWA stood in front of a box on a waypoint or crept into the 1.24 m gap between the box and a wall (2 of 2 runs asked DAGA); with 24 / 32 all the time it drove 0.1 to 0.2 m beside a free route (median; 0.01 m with 30 / 28). | `guided_nav_supervisor.py` `set_dwa_bias` | no: two parameters of stock DWA |
| **`acc_lim_theta` 6.4** (was 3.2), reason 4 above. | `dwa_local_planner.yaml` | no |
| **Keep-out escape.** If the rover stands inside a keep-out distance for 1.5 s, the costmap radius is 0.45 m (still above the body's corner circle: 0.429 m since v0.3.4, 0.437 m before) until the rover is out, at most 8 s. The collision monitor is unchanged. **Not seen in any run so far, so untested in motion.** | `_update_escape`, `set_costmap_radius` | no |
| **Reroute request.** A wall that the route only runs beside is no longer reported to DAGA as the obstacle: only LiDAR-marked cells within 0.35 m of the route line count (was 0.55 m), or the blockage the rover waits at. | `find_blocker` | no |
| The plugin checks the move_base goal against the end of the DAGA route (`/guided_nav/goal`), because the plan it returns now ends at the DWA target. | `daga_path_planner.cpp` | no |

### 11.3 Checks (replay of the real DAGA routes of 2026-12-15, Map 1, 0.5 m/s, no windows)

Headless kinematic runs unless marked. "Corner route" = the 38 m route of test 2, the one with the corner that stalled.

| Run | Result |
|---|---|
| goal 0.5 m beside a wall, v0.2.1 | `GOAL_BLOCKED` 1.81 m before the goal |
| same, v0.3.0 | `GOAL_REACHED` at 0.33 m, 0 reroutes |
| corner route with weights 30 / 28 all the time (before the weight switch): 9 runs of the corner, 2 full runs | all past the corner, full runs `GOAL_REACHED`, 0 reroutes, smallest gap 0.29 to 0.32 m, largest cross-track error 0.57 to 0.59 m (at the corners, where the route points were moved) |
| corner route, full: 2 runs with 24 / 32 all the time, 1 run with the final weight switch | `GOAL_REACHED` at 0.34 to 0.35 m, 0 reroutes, smallest gap 0.31 to 0.32 m |
| the other routes, free, final code (23 m, 45 m, 51 m) | `GOAL_REACHED` at 0.33 to 0.35 m, 0 reroutes, smallest gap 0.32 to 0.33 m |
| 0.6 m box on waypoint 2 of 6 (27 m route), 2 runs | `WP_SKIPPED 2/6 ... passed 0.93 m beside it`, `GOAL_REACHED ... skipped_wp=2`, 0 reroutes, smallest gap 0.30 m |
| 0.6 m box on the goal | `GOAL_REACHED dist=1.04m ... note=stopped_beside_blocked_goal`, 0 reroutes |
| 51 m route with three boxes: on the route, on waypoint 3, on the goal | `GOAL_REACHED dist=1.15m ... note=stopped_beside_blocked_goal skipped_wp=3`, 0 reroutes, smallest gap 0.29 m |
| **Gazebo + SITL**, 51 m route, box on waypoint 3 | `WP_SKIPPED 3/7 ... passed 0.97 m beside it`, `GOAL_REACHED` at 0.34 m, 141 s, 0 reroutes, smallest gap 0.23 m |
| **Gazebo + SITL**, 51 m route, box on the goal | `GOAL_REACHED dist=1.17m ... note=stopped_beside_blocked_goal`, 115 s, 0 reroutes, smallest gap 0.29 m |
| 7 m wall across a corridor | DWA cannot pass: reroute request with the wall as the obstacle (the replay cannot answer; with MATLAB this is the normal DAGA reroute) |

### 11.4 Limits of v0.3.0

- **Not run on KITI.** With real MATLAB DAGA see sections 12.1 and 12.6. The numbers of 11.3 are from the kinematic stand-in and the Gazebo skid-steer model.
- **A gap only a little wider than 1.10 m** (two keep-out distances) is open in the costmap by one or two 0.05 m cells, but DWA cannot hold such a line. If DWA picks that side it stands still and R1 asks DAGA after 3 s. Seen with the 1.24 m gap between a box on waypoint 3 and a wall, before the weight switch.
- **In Gazebo the rover stood for more than 1 s at one wall corner** (`ROUTE_BLOCKED`, then `ROUTE_CLEAR` 3 s later, no reroute). The 3 s limit of R1 was close.
- With the route points moved, the rover drives beside the DAGA line at wall corners: up to 0.6 m in the replays, **0.79 m at a double corner and 0.70 m at a single corner in the runs with real MATLAB DAGA (section 12.1)**. PLANNED and EXECUTED differ there by that much; the records keep DAGA's own waypoints.
- An obstacle wider than the LiDAR marks at 3 m (`obstacle_range`) is not seen whole: the rover can wander along it until R2 (12 s without progress) asks DAGA.
- A blocked goal ends as `GOAL_REACHED` with the note, about 1.0 to 1.2 m from the goal point for a 0.6 m box. If that should count as something else in the thesis tables, filter on `note=stopped_beside_blocked_goal`.

## 12. Version 0.3.1 (2026-12-16): the Pixhawk's own lat/lon to metres conversion

### 12.1 The runs that showed it: v0.3.0 with real MATLAB DAGA (the user's tests, 2026-12-16 morning)

Gazebo + SITL, `guided_nav_sim.launch gui:=false spawn_obstacle:=false`, Map 1, 0.5 m/s, no obstacle added. Read from the mission records and the ROS log.

| Run | DAGA route | Result | Goal distance in the goal status | `goal_error_m` of the mission recorder |
|---|---|---|---|---|
| 08:12 | cells (49,14) to (5,33), 11 waypoints, 51.4 m, 3 legs touching a wall corner | `GOAL_REACHED`, 116.7 s, 0 reroutes | 0.33 m | 0.56 m |
| 08:17 | (5,33) to (48,14), 6 waypoints, 55.1 m, no leg within 0.6 m of a wall | `GOAL_REACHED`, 129.1 s, 0 reroutes | 0.34 m | 0.34 m |
| 08:20 | (47,14) to (2,32), 10 waypoints, 52.2 m, 2 legs touching a wall corner | `GOAL_REACHED`, 130.1 s, 0 reroutes | 0.33 m | 0.56 m |

Largest distance beside the DAGA line: 0.79 m at the double corner of run 1, 0.70 m at a corner of run 3, 0.70 to 0.90 m in the first seconds of runs 2 and 3 (U-turn from the heading of the run before). The rover centre was never closer than 0.57 m to a map obstacle. No `ROUTE_BLOCKED`; no stop of 0.8 s or more except 0.9 s at the very start of run 3 (turning round). With v0.2.1 on 2026-12-15 the same kind of routes needed 2 and 1 reroutes (302 s, 273 s).

The two goal numbers of runs 1 and 3 disagree by more than 0.2 m. That is the subject of this section.

### 12.2 Cause

A DAGA waypoint is a lat/lon. DWA, the costmap and the Pixhawk's local pose work in metres from the EKF origin. Up to v0.3.0 `geo.py` did that conversion with the WGS84 radii of curvature (the equations of `daga_simulation/daga_geo.py`). ArduPilot does it differently, inside the EKF and when it reports its position as lat/lon:

```
north = dlat_deg * 111318.84502145034
east  = dlon_deg * 111318.84502145034 * cos(latitude half way between the two points)
```

(`LATLON_TO_M` in `libraries/AP_Math/definitions.h`, `Location::get_distance_NE`, `offset_latlng` and `longitude_scale` in `libraries/AP_Common/Location.cpp`, Rover-4.4.0.) At 23.88 N the WGS84 conversion gives **0.51 % fewer metres north-south** and 0.06 % more east-west. The EKF frame is defined by ArduPilot's conversion, so a waypoint converted with WGS84 lands at another place than the Pixhawk means by that lat/lon: 0.22 m at 43 m north of the origin (run 1), 0.23 m at 46 m (run 3), 0.005 m at 1 m (run 2).

Recomputed from the three mission records (last fix of the rover against the DAGA goal):

| Run | rover to the goal as v0.3.0 placed it | rover to the goal as the Pixhawk places it | goal status said | recorder said |
|---|---|---|---|---|
| 08:12 | 0.341 m | 0.555 m | 0.33 m | 0.56 m |
| 08:17 | 0.345 m | 0.340 m | 0.34 m | 0.34 m |
| 08:20 | 0.334 m | 0.557 m | 0.33 m | 0.56 m |

Both numbers of every run are reproduced. On the real KITI this is a position error of **0.5 m per 100 m north-south** from the EKF origin (the place where the Pixhawk got its first good fix).

### 12.3 What v0.3.1 changes

| Change | Where |
|---|---|
| ArduPilot's conversion, `ll_to_enu_ap` / `enu_to_ll_ap`; the WGS84 one stays as `ll_to_enu_wgs84` / `enu_to_ll_wgs84`; `set_model()` chooses what `ll_to_enu` / `enu_to_ll` / `distance_m` use. Default `ardupilot` | `src/…/geo.py` |
| Parameter `latlon_model: ardupilot` (the other value: `wgs84`). Used for the route, the paired origin, and the lat/lon written into a reroute request | `config/nav/guided_nav.yaml`, `scripts/guided_nav_supervisor.py` |
| `/guided_nav/status` has `latlon_model` and `fix_vs_pose_m` (the Pixhawk's GPS fix converted to metres against its local pose). 3 s after a mission ends: event `LATLON_CHECK model=… standing … m from the EKF origin, the Pixhawk GPS fix and its local pose agree within … m`. With the right model this stays at centimetres | `scripts/guided_nav_supervisor.py` |
| TEST ONLY: the fake Pixhawk writes its fix with ArduPilot's conversion; the obstacle spawner uses the supervisor's model, so the box stands where the rover will drive | `scripts/sim_fake_fcu.py`, `scripts/sim_spawn_obstacle.py` |
| The old node `guided_follower_node.py` (not part of Option A) has the same parameter | `scripts/guided_follower_node.py` |

No topic, no payload and nothing of DAGA changed. Nothing is planned by this change: it is the unit conversion of DAGA's own waypoints. Back to the old behaviour for one run: `nav_params:="{latlon_model: wgs84}"`.

### 12.4 What is checked and what is not

- 85 unit tests pass (6 new: ArduPilot's numbers by hand, the 0.51 % / 0.06 % difference, the switch, the paired origin, the config). Glue check 4 of 4, now with a fake Pixhawk that uses ArduPilot's conversion; `fix_vs_pose_m` 0.00 m in all 4 cases.
- The numbers of the 3 runs of 12.1 are reproduced (table in 12.2).
- Run in Gazebo + SITL with real MATLAB DAGA on 2026-12-16 (section 12.6): goal status distance and `goal_error_m` agree, and the `LATLON_CHECK` event shows 0.01 m at 49 m from the EKF origin.

### 12.5 A side effect in the simulation only: the Gazebo walls

`daga_simulation` places the Gazebo walls in WGS84 metres, and SITL turns Gazebo metres into lat/lon with ArduPilot's conversion. So the simulated world itself disagrees by 0.51 % north-south: a wall is not at the lat/lon DAGA has for it (up to 0.23 m at the north end of Map 1). The real world has no such disagreement.

With `latlon_model: ardupilot` the rover reaches the lat/lon DAGA asked for, and so the DAGA route lies up to 0.23 m further north against the Gazebo walls than with `wgs84`. Computed for the routes of 12.1 (gap between the route line and the nearest wall cell):

| Wall corner (obstacle cell) | `wgs84` (v0.3.0) | `ardupilot` (v0.3.1) |
|---|---|---|
| (32,19), leg (32,18) to (31,19) | 0.002 m | 0.068 m |
| (31,21), leg (31,20) to (30,21) | 0.002 m | 0.072 m |
| (23,28), leg (24,28) to (23,29) | 0.002 m | route line 0.07 m inside the wall corner |
| (23,28), leg before that corner | 0.50 m | 0.38 m |

The corner at cell (23,28) therefore gets harder in the simulation and the other two easier. The route already touched all three corners in v0.3.0 and DWA drove round them (section 11). This corner was driven with v0.3.1 on 2026-12-16 (section 12.7): passed, in Gazebo + SITL with a pause. A clean fix is to build the simulated world with ArduPilot's conversion too. **The user decided for it on 2026-12-16 and it is done: section 13.** The table above describes the simulated world as it was until then.

### 12.6 v0.3.1 with real MATLAB DAGA and an obstacle (the user's tests, 2026-12-16 09:13 and 09:18)

Gazebo + SITL, `guided_nav_sim.launch gui:=false obstacle_at:=wp:3` and `... obstacle_at:=goal`, Map 1, 0.5 m/s, a 0.6 m box put on the DAGA route by `sim_spawn_obstacle.py` when the route arrives (MATLAB does not know of it). `latlon_model=ardupilot`. Read from the mission records and the ROS log; distances to walls and to the box are in the Gazebo world.

| | Box on waypoint 3 (09:13) | Box on the goal (09:18) |
|---|---|---|
| DAGA route (cells) | (49,14) (31,17) (29,20) (25,27) (24,30) (3,31), 6 waypoints, 54.4 m | (49,14) (33,17) (32,18) (31,19) (30,20) (25,29) (24,31) (3,32), 8 waypoints, 54.3 m |
| Events | `DWA_WEIGHTS path 24 / goal 32`, `WP_SKIPPED 3/6 (obstacle on the waypoint: DWA passed 1.18 m beside it)`, 19 s later `DWA_WEIGHTS path 30 / goal 28` | `GOAL_COVERED ... stop beside it, 1.03 m from the goal`, 7 s later `GOAL_REACHED by=beside_blocked_goal` |
| Goal status | `GOAL_REACHED dist=0.34m time=151.9s reroutes=0 by=follower skipped_wp=3` | `GOAL_REACHED dist=1.06m time=143.3s reroutes=0 by=follower note=stopped_beside_blocked_goal` |
| `goal_error_m` of the recorder | 0.34 m | 1.07 m |
| Reroute requests to DAGA | 0 | 0 |
| Rover centre to box centre, smallest | 0.95 m (0.3 to 0.4 m between body and box) | 1.07 m at the stop (about 0.5 m between body and box) |
| Furthest beside the DAGA line | 1.27 m, going round the box (12 s more than 0.3 m off) | 0.60 m at the wall corner of cell (32,19) |
| Rover centre to the nearest wall, smallest | 0.63 m | 0.61 m |
| Stops of 0.8 s or more while driving | 0 | 0 |
| "DWA planner failed" lines | 4 (in 1 s, when the box came into the costmap) | 8 (in 1 s, when the box on the goal came into the costmap) |
| `LATLON_CHECK` | 0.01 m, standing 49.1 m from the EKF origin | 0.01 m, standing 48.7 m from the EKF origin |

What these two runs show and what they do not:

- Tasks (2) and (3) of v0.3.0 work with real MATLAB DAGA in Gazebo + SITL: a blocked intermediate waypoint is skipped, and with a blocked goal the rover stops beside it and ends the mission. One run each.
- The new conversion works in the full stack: the Pixhawk's fix and its local pose agree within 0.01 m at 49 m from the origin (the old conversion gave 0.22 to 0.23 m there), and the goal status and the recorder now give the same goal distance.
- The second route went round the wall corner of cell (32,19) (route line 0.07 m from the wall with the new conversion) without a stop. **Neither route used the corner at cell (23,28)**, the one that got harder in the simulation (12.5). It is still not driven with v0.3.1.
- No run needed a DAGA reroute, so the reroute path of v0.3.x has not run with real MATLAB DAGA yet (it did with v0.2.1 on 2026-12-15).

### 12.7 The wall corner at cell (23,28) with v0.3.1 (replays, 2026-12-16 09:33 to 10:08)

Asked for by the user. Replays of recorded DAGA routes that use this corner (`route_csv:=`, no MATLAB, nothing planned), `latlon_model: ardupilot` unless stated. A replay is a check of this package, not a DAGA run. **All runs of this section used the simulated walls as they were before section 13** (walls in WGS-84 metres).

**Headless (kinematic stand-in, real time, walls as in Gazebo, the fake Pixhawk uses ArduPilot's conversion):**

| Route (recorded on) | Direction at the corner | Result | At the corner (within 3 m of the wall cell) |
|---|---|---|---|
| 2026-12-16 08:12, 2 runs | south to north | `GOAL_REACHED` 0.34 / 0.31 m, 113.5 / 121.5 s, 0 reroutes | 15.7 / 19.4 s, longest standstill 0 / 1.0 s |
| 2026-12-16 08:20 | south to north | `GOAL_REACHED` 0.34 m, 128.0 s, 0 reroutes | 21.1 s, longest standstill 0.6 s |
| 2026-12-15 22:33 (the route that stalled here with v0.2.1) | south to north | `GOAL_REACHED` 0.31 m, 109.5 s, 0 reroutes | 18.0 s, no standstill |
| 2026-12-15 22:43, 2 runs | north to south | `GOAL_REACHED` 0.35 / 0.32 m, 101.7 / 109.4 s, 0 reroutes | 17.5 / 19.2 s, no standstill |

6 of 6. Smallest true gap between the body and a wall over each whole run: 0.31 to 0.33 m. Furthest beside the DAGA line: 0.68 to 0.73 m. In one of the two north-to-south runs the waypoint at cell (24,28) was logged `WP_SKIPPED 4/10 (obstacle on the waypoint: DWA passed 0.82 m beside it)`: with the new conversion this waypoint lies 0.38 m from the simulated wall instead of 0.50 m, which is at the limit of the "obstacle on the waypoint" test (0.35 m). There is no obstacle on it; the wall is beside it.

**Gazebo + SITL, route of 08:12 (cells (49,14) to (5,33)), `spawn_obstacle:=false`:**

| Run | Simulation speed | Result | At the corner |
|---|---|---|---|
| `ardupilot`, live map off | 0.72 x real time | `GOAL_REACHED` 0.34 m, 166.4 s, 0 reroutes, `LATLON_CHECK` 0.01 m | 35.6 s within 3 m. The rover crept round for about 24 s with the body 0.23 to 0.28 m from the wall (collision monitor `SLOW`), stood still 7.5 s in total, longest 3.8 s. `ROUTE_BLOCKED` was logged and `ROUTE_CLEAR after 26.8 s` followed; no reroute request |
| `ardupilot`, live map on, Chrome busy on the VM | about 0.4 x | `GOAL_REACHED` 0.34 m, 316.7 s, 0 reroutes | 71 s within 3 m. `ROUTE_BLOCKED`, then `KEEPOUT_ESCAPE on` (the first time this rule fired in any run), off after 8.1 s by its time limit, `ROUTE_CLEAR after 46.8 s`; no reroute request |
| `wgs84` (as v0.3.0), live map off, Chrome busy | 0.35 x, 44 stale-pose stops | not finished in the 440 s of the test (4.2 m before the goal, still driving) | 67 s within 3 m, longest standstill 1.9 s, no `ROUTE_BLOCKED`, body 0.30 to 0.32 m from the wall |
| for comparison: 12.1 run 1, real MATLAB, v0.3.0 (`wgs84`) | about 0.9 x | `GOAL_REACHED` 0.33 m, 116.7 s, 0 reroutes | no stop of 0.8 s or more |

What this shows:

- With v0.3.1 the corner is passed in every run and no run asked DAGA for a reroute.
- In Gazebo + SITL it is passed with a small margin only: in both `ardupilot` runs the rover hugged the wall (body 0.23 to 0.28 m from it, inside the 0.30 m slow zone of the collision monitor), `ROUTE_BLOCKED` was logged, and the rule R1 (3 s standing still, then a reroute request) was within reach. This did not happen at this corner with `wgs84` in three Gazebo passes (12.1 runs 1 and 3, and the slow run above).
- The cause is the one of 12.5: in the simulation the route lies 0.07 m inside this wall corner with the new conversion, because the simulated walls and SITL's lat/lon disagree. On the real KITI the walls are where the lat/lon says.
- **Not a clean comparison.** The Gazebo runs ran at different speeds because Chrome on the VM used one CPU core and more at times; the `wgs84` run did not finish. Two runs at the same speed, one per conversion, are still to be done on a quiet VM.
- A slow simulation is a problem of its own: at 0.35 to 0.4 x real time the pose reaches the Jetson side at about 4 Hz, the stale-pose guard stops the rover again and again, and a mission takes 2 to 3 times as long.

## 13. Version 0.3.2 (2026-12-16): the simulated walls follow the Pixhawk's conversion too

### 13.1 Why

Section 12.5: SITL turns Gazebo metres into lat/lon with ArduPilot's conversion, but `daga_simulation` had placed the walls in WGS-84 metres (the DAGA calibration's metres used directly as Gazebo metres). In the simulation a wall therefore did not stand at the lat/lon DAGA has for it. With `latlon_model: ardupilot` (v0.3.1) the rover goes to the lat/lon DAGA asks for, so the DAGA route lay up to 0.07 m inside the wall corner of cell (23,28), and that corner was passed in Gazebo with a small margin only (12.7). The real world has no such disagreement. The user chose to rebuild the simulated walls ("1", 2026-12-16 10:19) and approved the list of changes (10:29).

That SITL uses ArduPilot's conversion is read from its source (Rover-4.4.0, `libraries/SITL/SIM_Aircraft.cpp` `update_position()`: `location = origin; location.offset(position.x, position.y)`) and seen in data: on 257 reroute requests with Gazebo ground truth in `daga_simulation/results/validation_runs`, GPS minus ground truth is 0.04 m (median) and does not grow with distance when ArduPilot's conversion is used, and grows by 0.6 % of the distance north with WGS-84.

### 13.2 What changed

In `daga_simulation` (the files as they were: `~/backups/sim_walls_ardupilot_2026-12-16_before/`, with `MD5SUMS.txt`):

| File | Change |
|---|---|
| `src/daga_simulation/daga_geo.py` | only the last block, "Simulator frame": `gazebo_to_gps`, `gps_to_gazebo`, `grid_to_gazebo` now use ArduPilot's conversion between Gazebo metres and lat/lon; new `gazebo_to_grid`, `grid_cell_in_gazebo`, `ardupilot_ll_to_enu`, `ardupilot_enu_to_ll`; switch `SIM_LATLON_MODEL = 'ardupilot'`. The port of the DAGA calibration above it (grid, calibration, WGS-84, `grid_to_gps`, `gps_to_grid`) is not touched |
| `scripts/build_world_from_daga_map.py` | box size and angle from `grid_cell_in_gazebo()`; each box is turned along its longer side |
| `worlds/map1.world`, `map2.world`, `map3.world` | generated again with that script: the same 34 / 28 / 19 boxes with the same names, new poses and sizes |
| `scripts/spawn_blocking_obstacle.py` (obstacle spawner of the Mission-mode stack) | 3 places where Gazebo metres went straight into the DAGA grid now go through lat/lon (`gazebo_to_grid`) |
| `README_SIMULATION.md` | one paragraph in "Coordinate convention" |

The placement is now: grid point, to lat/lon with the DAGA calibration (WGS-84, as MATLAB does), to Gazebo metres with ArduPilot's conversion. In Gazebo one cell of Map 1 is 1.0064 m along rows and 1.0008 m along columns (it was 1.0014 m both ways), and the two grid axes are 89.96 degrees apart.

In this package: `simworld.py` and the older `scripts/offline_follow_test.py` build the walls of the headless test world with the same `daga_geo.grid_to_gazebo()`, so headless walls and Gazebo walls stay the same; 3 new unit tests (`TestSimWalls`).

Not changed: DAGA, MATLAB, every lat/lon that goes to or comes from MATLAB, all topics and payloads, `daga_navigation`, the driving code of this package (supervisor, DWA settings, collision monitor, bridge), the rover's start cell and SITL's home.

### 13.3 What it does to the simulated world

| | Map 1 | Map 2 | Map 3 |
|---|---|---|---|
| Wall box corners moved (old world file to new), median / largest | 0.129 / 0.250 m | 0.094 / 0.220 m | 0.025 / 0.203 m |
| Largest distance between a wall box corner and the lat/lon DAGA has for it, old world | 0.249 cell | 0.222 cell | 0.212 cell |
| The same, new world | 0.006 cell | 0.003 cell | 0.003 cell |

Gap between the recorded DAGA routes and the nearest wall box, with the route placed as the Pixhawk places lat/lon (computed from the world files; a DAGA route through a wall corner should touch it, gap 0):

| Route (2026-12-16) | Leg (cells) | Old world | New world |
|---|---|---|---|
| 08:12 and 08:20 | (24,28) to (23,29), past wall cell (23,28) | 0.070 m inside the wall | 0.000 m |
| 08:12 and 08:20 | the leg before it, to (24,28) | 0.379 m | 0.503 m |
| 08:12, 08:20, 09:18 | (32,18) to (31,19), past wall cell (32,19) | 0.068 m | 0.001 m |
| 08:12 | (31,20) to (30,21), past wall cell (31,21) | 0.072 m | 0.004 m |
| 08:17 (no corner touched) | smallest gap of the route | 0.730 m | 0.643 m |
| 09:13 (no corner touched) | smallest gap of the route | 0.594 m | 0.619 m |

So in the new world a DAGA route touches a wall corner exactly, as DAGA plans it and as on the real ground, and no route line lies inside a wall. Driving round such a corner is still DWA's job (section 11).

### 13.4 Checks, all without a launch

- Every wall box of the 3 new world files: its 4 corners, turned into lat/lon with this package's own implementation of ArduPilot's conversion (`geo.py`, the one that agreed with the Pixhawk within 0.01 m in the runs of 12.6) and into the DAGA grid with `gps_to_grid`, are within 0.007 cell (7 mm) of the grid corners of the box. Every occupied cell centre is inside a box and no free cell centre is.
- `daga_simulation/scripts/coordinate_check.py` (its offline part): grid to GPS to Gazebo and back, residual 0 on the 3 maps.
- The world files are well-formed XML and have the same structure as the old ones; apart from the header comment, only numbers in the wall, floor and camera lines changed. (`gz sdf -k` could not be used as a check: it does not return on this VM, on the old files either.)
- 88 unit tests pass (3 new: every headless wall cell at DAGA's lat/lon as the Pixhawk places it; the three route corners touch the wall and are not inside it; the cell size). Glue check 4 of 4. `scripts/offline_follow_test.py` 7 of 7.
- All changed Python files compile; `catkin_make` exit 0.

What these checks cannot show (that Gazebo loads the new files, where the rover starts, how DWA drives the corner of cell (23,28) in the new world) was looked at in one Gazebo run: section 13.7.

### 13.5 What to keep in mind

- Results made in the simulation before 2026-12-16 10:37 used the old walls. Compared with later runs, wall positions differ by up to 0.25 m in Gazebo (0.13 m typical on Map 1).
- The Mission-mode stack (`daga_navigation` + the nodes of `daga_simulation`) runs in the same new world. Its code is unchanged; what it sees through GPS now agrees with the walls there too.
- The ground truth columns of `validate_simulation.py` (`gt_gps`) now use ArduPilot's conversion as well, so "GPS minus ground truth" no longer grows with the distance from the reference cell.

### 13.6 Going back

Set `SIM_LATLON_MODEL = 'wgs84'` in `daga_simulation/src/daga_simulation/daga_geo.py` and run `python3 scripts/build_world_from_daga_map.py --all --outdir worlds` in `daga_simulation` (the headless walls of this package follow by themselves), or copy the files back from the backup folder.

### 13.7 First Gazebo + SITL run on the new walls (2026-12-16 11:49, with the user's OK)

One replay of the DAGA route of 08:12 (cells (49,14) to (5,33), through the corner of cell (23,28)); `route_csv:=`, no MATLAB, nothing planned, `spawn_obstacle:=false`, `gui:=false`, `live_map:=false`, `latlon_model: ardupilot`. Chrome was open on the VM but quiet; the simulation ran at 0.91 x real time. A replay is a check of this package and of the simulator, not a DAGA run.

**The simulator itself:**

- Gazebo loaded the new world: asked while it ran (`/gazebo/get_link_state`), all 34 wall boxes of Map 1 stood at the poses of the new world file (difference 0.0000 m; up to 0.232 m from the old file).
- The rover started at Gazebo (0.000, -0.001), which is cell (49.00, 14.00), as before.
- The Pixhawk's local pose against Gazebo ground truth (886 samples over the drive): median 0.03 m, 95 % 0.07 m, largest 0.10 m. `LATLON_CHECK` at the end: GPS fix and local pose agree within 0.01 m, 47.9 m from the EKF origin.

**The drive, beside the run of 12.7 on the old walls (same route, same settings, same `ardupilot` conversion):**

| | Old walls (09:49, 12.7) | New walls (11:49) |
|---|---|---|
| Simulation speed | 0.71 x real time | 0.91 x real time |
| Result | `GOAL_REACHED` 0.34 m, 0 reroutes | `GOAL_REACHED` 0.35 m, 0 reroutes |
| Drive time, real / simulated seconds | 166.4 / 117.7 s | 124.4 / 113.3 s |
| Within 3 m of the corner of cell (23,28), simulated seconds | 25.2 s | 19.6 s |
| Standing still there (under 0.05 m/s), simulated seconds | 5.0 s, longest 2.0 s | 1.9 s, longest 0.5 s |
| `ROUTE_BLOCKED` at the corner | yes, `ROUTE_CLEAR after 26.8 s` | no |
| KITI body to the nearest LiDAR point there (collision monitor), smallest / median | 0.23 / 0.28 m | 0.28 / 0.32 m |
| Rover centre to the nearest wall, smallest | 0.54 m | 0.57 m |
| Furthest beside the DAGA line at this corner | 0.69 m | 0.60 m |
| "DWA planner failed" lines in the log | 73 | 24 |
| Reroute requests, collision monitor `STOP`, stale-pose stops | 0, 0, 0 | 0, 0, 0 |

From Gazebo ground truth of the new run (not recorded in the old one): the smallest true gap between the simulated rover body (0.60 x 0.56 m) and a wall was 0.26 m, at this corner; for the real KITI rectangle (0.711 x 0.508 m) at the same poses 0.29 m, under 0.30 m for 3.0 s. No contact. `KEEPOUT_ESCAPE` did not fire.

What this shows and what it does not:

- The new world files work in Gazebo, the walls are where the files say, and the rover's GPS, its local pose and the Gazebo world agree.
- At the corner of cell (23,28) the rover no longer logged `ROUTE_BLOCKED`, stood still less than half as long and kept about 0.05 m more room than on the old walls. This fits the geometry of 13.3 (the route line touches the corner instead of lying 0.07 m inside the wall).
- **It is one run, and not at the same simulation speed as the run it is compared with** (0.91 x against 0.71 x). The nodes of this package run on real time while the rover moves in simulated time, so the speed of the simulation changes how DWA drives. The geometry of 13.3 is exact; how much of the easier passage comes from the walls and how much from the faster simulation is not separated by these two runs.
- The corner is still tight for DWA: the KITI rectangle came within 0.29 m of the wall and the collision monitor was in `SLOW` for part of the passage. That is the route touching a wall corner, as DAGA plans it (section 11), not an effect of the simulator.
- Not done in this run: real MATLAB DAGA and an obstacle (both followed in 13.8), and the opposite direction through this corner.

Two things seen in the log that are not about the walls: (1) in every replay the mission record has `executed_length_m` of about 10 400 km and a huge cross-track maximum, because the replay sends its route before SITL has a GPS fix and the recorder takes the first fix (0, 0) as a point; the user's runs with real MATLAB do not show this. (2) On shutdown `mavros_bridge.py` once logged `publish() to a closed topic` (it sent a TF while ROS was closing); it happened 7 s after `GOAL_REACHED`, during the stop of the launch.

### 13.8 Real MATLAB DAGA on the new walls (the user's tests, 2026-12-16 12:02 to 12:35)

Four separate launches of `guided_nav_sim.launch`, Gazebo + SITL, Map 1, 0.5 m/s, `latlon_model: ardupilot`. Read from the mission records (`results/guided_nav/missions/20261216_12*`) and the roslaunch logs.

| | 12:02 | 12:15 | 12:22 | 12:31 |
|---|---|---|---|---|
| Launch arguments | `gui:=true spawn_obstacle:=false` | `gui:=false obstacle_at:=wp:3` | `gui:=true obstacle_at:=wp:3` | `gui:=true obstacle_at:=goal` |
| DAGA route | (49,14) to (3,32), 7 waypoints, 55.9 m | (49,14) to (3,32), 6 waypoints, 54.4 m | (49,14) to (2,32), 8 waypoints, 54.4 m | (49,14) to (2,31), 6 waypoints, 56.6 m |
| Event | none | `WP_SKIPPED 3/6 ... passed 1.06 m beside it` | `WP_SKIPPED 3/8 ... passed 1.12 m beside it` | `GOAL_COVERED ... 1.00 m from the goal` |
| Goal status | `GOAL_REACHED dist=0.33m time=177.2s reroutes=0` | `GOAL_REACHED dist=0.34m time=165.4s reroutes=0 skipped_wp=3` | `GOAL_REACHED dist=0.34m time=301.9s reroutes=0 skipped_wp=3` | `GOAL_REACHED dist=1.19m time=191.8s reroutes=0 note=stopped_beside_blocked_goal` |
| `goal_error_m` of the recorder | 0.35 m | 0.36 m | 0.37 m | 1.21 m |
| `ROUTE_BLOCKED`, collision monitor `STOP`, reroute requests | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| Stale-pose events | 0 | 1 | 3 | 0 |
| GPS rate seen by the recorder | 5.8 Hz | 6.4 Hz | 3.9 Hz | 5.3 Hz |

- All four reached the goal without a reroute; the blocked waypoint was skipped twice and the blocked goal ended beside the box, as in 12.6 on the old walls.
- The simulation ran slower than in the morning (GPS 9.1 Hz in 12.1, 7.5 Hz in 12.6); three of the four launches had the Gazebo window open. The 12:22 run took 301.9 s at 3.9 Hz. The times of these runs are therefore not comparable with the morning's.
- No run needed a DAGA reroute, so that is still unseen with v0.3.x and real MATLAB.

**Where a mission starts.** In all four runs the rover's GPS at the start was cell (49.01, 13.99) and the DAGA route started at cell (49,14). That is the rule "START = the rover's current position" (MATLAB reads the rover's GPS), not a change: each run was a new launch, and a new launch spawns the rover at `start_row` / `start_col` (default 49 / 14, the home cell). In the morning session (12.1) three missions ran in one launch: the second started at cell (5,33), where the first had ended, and the third at cell (47,14). To start a mission from where the rover stands, keep the launch running after `GOAL_REACHED` and run the MATLAB initial script again. `obstacle_each_mission:=true` puts a new box on every new initial route and removes the old one (in the code; not yet tried with real MATLAB over several missions); without it only the first mission gets a box and it stays.

## 14. Version 0.3.3 (2026-12-16): the simulated rover drawn as the real KITI, in Gazebo and in RViz

The user's request: use the robot description of the real KITI so that the simulation shows the original robot, and show the simulation data in RViz at the same time, with a launch file and not a separate RViz package.

### 14.1 What it is: a change of the LOOK only

```bash
roslaunch daga_guided_follower guided_nav_sim.launch rover_model:=kiti rviz:=true
```

`rover_model:=box` is the default: without the argument the launch starts exactly the nodes it started in v0.3.2. With `rover_model:=kiti`:

| Where | What you see | How |
|---|---|---|
| Gazebo | the same simulated vehicle, drawn with the parts of the real KITI instead of the orange box and the four black wheels | `scripts/sim_spawn_kiti_rover.py` reads `daga_simulation/models/kiti_rover_sim/model.sdf` as it is, removes its `<visual>` elements and adds one visual per part of `urdf/kiti_look.urdf` to the body link |
| RViz | the same parts as a robot model that moves with the rover, on top of the LiDAR scan, the local costmap, the DAGA route, the DWA plan, the footprint and the goal | `launch/include/kiti_model.launch` + `config/nav/guided_nav_kiti.rviz` |

**Nothing that decides how the rover drives is touched.** Mass, wheels, friction, collision shapes, IMU, LiDAR (position, rate, range, noise) and the ArduPilot plugin stay those of `kiti_rover_sim`, the model of every validation run so far. The spawner proves it before every spawn: it compares the model with the KITI picture and the plain model with all `<visual>` elements left out (`kiti_model.physics_signature`) and spawns the plain model if they differ. It also spawns the plain model, with an error line in the log, if the URDF or one of its mesh files is missing, so a run never fails because of the picture. The model name in Gazebo stays `kiti_rover_sim` and `/daga_sim/rover_start` is set as before, so the obstacle spawner, the recorder and the live map see no difference. The navigation stack does not read the picture at all: no planner, no costmap and no command depends on it. **The wheels of the picture do not turn**, in Gazebo and in RViz: the picture is welded to the body.

### 14.2 What the user supplied, and why it is used this way

1. **`kiti_description`** (now `~/catkin_ws/src/kiti_description`, moved there on the user's request; no file in it was changed): a raw Fusion 360 export (fusion2urdf). Its `meshes` folder came empty: the nine files `kiti.xacro` names (`base_link.stl`, `old_component__*.stl`) do not exist, so the xacro cannot be shown as it is. As a vehicle for Gazebo + ArduRover SITL it would also be a different machine from the validated one, and not a correct one:

   | In `kiti.xacro` | Consequence |
   |---|---|
   | mass 100 kg in total (76.6 kg body, 3.69 kg per wheel) | the CAD default material, not the weight of the robot |
   | collision = the visual meshes, wheels included | wheels do not roll well on mesh collisions |
   | three of the six wheel joints (`Revolute 3`, `9`, `10`) and both fixed joints have their origin in another frame, 0.45 to 0.97 m away from the part | those wheels would swing round a point beside the robot instead of turning |
   | joint names with a space (`Revolute 6`) | awkward for the ArduPilot plugin and controllers |
   | no IMU, no LiDAR, no ArduPilot plugin, `gazebo_ros_control` with position controllers on the wheels | cannot be driven by ArduRover as it is |

   What it does give reliably is where things are (root frame `base_link`: origin on the ground under the middle axle, +X forward): six wheels at x +0.2032 / 0 / -0.2032 m, y about ±0.256 m, axle height 0.0768 m; a camera at x 0.293, z 0.502 m; the LiDAR at x 0.196, y 0.006, z 0.610 m.
2. **23 part-by-part STL files** (millimetres), copied by the user into `kiti_description/meshes` on 2026-12-16 14:20. They are the printed parts of the shell, each file in the frame of its own sub-assembly, not in one common frame.
3. **`kiti_description/Figure 1.jpg`**: a labelled picture of the robot (LiDAR and GNSS on the top cover at the front, cameras and headlights in the front band, flag on a stand at the right side, six wheels).

### 14.3 `urdf/kiti_look.urdf`: the STL parts put together

One link (`base_link`, the root frame of `kiti.xacro`), visuals only: no mass, no collision, no joint, no sensor. Each `<origin>` takes a part from the frame of its file to `base_link`. How the frames were found (nothing was measured on the robot):

| Parts | Frame of the files | How it was tied to `base_link` | Check |
|---|---|---|---|
| `Front_part_01`, `Body_rear_02`, `Front_LightCamera_mount_03`, `Front_bamper`, `Rear_bamper_09`, `Back_light_11_left/right`, `Antena_mount_bottom_16`, `Antena_holder_cap`, `Flag_17` | one common frame: the ten files fit each other as they are; front at -X, centre line at y = -209 mm | x: the axle holes of the chassis are at -296.5 / -93.3 / +109.9 mm and `kiti.xacro` has the wheels at +0.2032 / 0 / -0.2032 m, so x_base = -(x + 93.3 mm); z: the body stands on the chassis, z_base = z - 32.7 mm | front and rear half of the body meet within 0.1 mm; the camera of `kiti.xacro` lies inside the front band; the flag holder ends up on the right side wall, as in the picture |
| `Chesis_07` | own frame | axle 28 mm under the chassis top, axle height 76.8 mm from `kiti.xacro` | chassis top = underside of the body (104.2 mm) |
| `Cover_front_04`, `Cover_rear_05`, `CoverToBodyMount_06` | own frame, drawn upside down | turned round X; the ring stands on the body rim | the outline of the cover is about 3 mm larger than the outline of the body all round and the same left and right (a lid slightly larger than the body); ring flush with the tab of the rear body within 1 mm |
| `Lidar_mount_14`, `Lidar_mount_top_15` | own frame | x from the LiDAR of `kiti.xacro`; the sloped underside lies on the sloped front cover | gap to the cover between -0.1 and +1.2 mm at six points |
| `Front_camera_mount_10` | same file frame as the LiDAR mount | behind the middle slot of the front band | inside the band in x and z |

Drawn as plain cylinders, because there is no STL file for them: the six wheels (positions and radius from `kiti.xacro`), the LiDAR itself (RPLIDAR A3 size, 76 x 41 mm, on its mount plate) and the flag pole. **Not drawn**, because their place on the robot could not be worked out: `Front_bottom_13_left/right`, `Back_light_glass_mount_12_left/Right`, `Front_shaft_18`, `Middle_shaft_19`. The GNSS antenna has no file. Colours follow the picture, one colour per part (the blue lower band of the body is part of the body mesh and stays grey).

What the put-together model says about the real robot (good to about 1.5 cm in height, because the heights come from how the parts fit):

| | From the STL parts | Used until v0.3.3 |
|---|---|---|
| length, bumper to bumper | 0.639 m (x -0.313 to +0.325) | 0.711 m (given by the user on 2026-12-15, `footprint.yaml`) |
| width | printed shell 0.477 m (top cover; the body under it 0.471 m), 0.557 m over the wheels (wheel centres from `kiti.xacro`, wheel width 0.045 m estimated) | 0.508 m (given by the user on 2026-12-15) |
| height | top cover 0.60 m, flag 1.10 m | not used |
| LiDAR | 0.196 m ahead of the middle axle, on the centre line; mount plate at 0.625 m, so the scan plane is at about 0.65 m (`kiti.xacro` has the LiDAR centre at 0.61 m) | simulation: x 0.10, z 0.33 m; `guided_nav.launch`: 0.10 / 0.33 then, 0.196 / 0.645 since 2026-12-17 |

In v0.3.3 nothing was changed because of these numbers. **Since v0.3.4 `footprint.yaml` uses the length and the width over the wheels (section 15).** The costmap circle and the LiDAR arguments are as before; the LiDAR and antenna positions are open points for the real robot (section 14.7).

### 14.4 Files

| File | Role |
|---|---|
| `urdf/kiti_look.urdf` | the picture: 17 STL parts of `kiti_description/meshes` and 8 cylinders on `base_link` |
| `src/daga_guided_follower/kiti_model.py` | no ROS: reads a URDF and works out where every visual part sits (joints at zero), builds the simulator model with the picture, `physics_signature`, the standing-still URDF, an STL reader for sizes |
| `scripts/sim_spawn_kiti_rover.py` | SIMULATION ONLY: spawns `kiti_rover_sim` with the picture; start pose worked out exactly like `daga_simulation/scripts/spawn_rover.py` |
| `scripts/kiti_display_urdf.py` | prints a URDF as a standing-still picture: every joint fixed, no inertia, no collision, no Gazebo tags |
| `scripts/kiti_model_check.py` | a report and drawings of the picture without Gazebo, RViz or a ROS master (section 14.6; six views since v0.3.5) |
| `launch/include/kiti_model.launch` | RViz side: `/kiti_model/robot_description`, `robot_state_publisher` with TF prefix `kiti`, static TF `base_link → kiti/base_link` |
| `launch/include/gazebo_kiti.launch` | Gazebo side: the world and Gazebo settings of `daga_simulation/launch/gazebo_rover.launch`, with the spawner above |
| `config/nav/guided_nav_kiti.rviz` | every display of `guided_nav.rviz` plus the robot model and the goal; 3-D view that follows the rover, a view from above is saved in the Views panel |
| `test/test_kiti_model.py` | the unit tests of the look (57 with those of the logo, section 16.5) |

Changed files of this package (the old ones are in `~/backups/kiti_look_2026-12-16_before/`): `launch/guided_nav_sim.launch` (new arguments `rover_model`, `kiti_x`, `kiti_y`, `kiti_z`, `kiti_yaw_deg`, `rviz_config`; the include of `gazebo_rover.launch` is skipped only with `rover_model:=kiti`), `launch/include/guided_nav_stack.launch` (new argument `rviz_config`, default the old file), `CMakeLists.txt` (three scripts, the `urdf` folder), `package.xml`. Nothing in `daga_simulation` or `daga_navigation` was changed, and no file inside `kiti_description` (the package was only moved into the workspace and received the user's STL files and picture). `kiti_description` is needed only with `rover_model:=kiti`.

### 14.5 Frames

```
odom → base_link                       mavros_bridge (Pixhawk pose), unchanged
       base_link → laser_link          static, unchanged
       base_link → kiti/base_link      static, new: kiti_x kiti_y kiti_z kiti_yaw_deg (all 0)
                   kiti/base_link → kiti/<every other link>   robot_state_publisher, once on /tf_static
```

- The TF prefix `kiti` keeps the link names of a description out of the navigation frames, so no URDF given with `urdf:=` can collide with `base_link`, `laser_link`, `odom` or `map`. `kiti_look.urdf` has only the one link.
- The RViz copy of a URDF has every joint fixed. All parts are then sent once as static transforms, they can never lag behind the body, and no `joint_state_publisher` is needed.
- `kiti_yaw_deg:=180` turns the picture round, in Gazebo and in RViz together. `kiti_z` lifts or lowers it.
- The middle of the picture is the middle axle of the KITI, and it is laid on the middle of the simulated vehicle.

### 14.6 Looking at the picture without a launch

```bash
rosrun daga_guided_follower kiti_model_check.py --png ~/to_windows/kiti_look.png
```

prints every part (file, triangles, where it ends up), the missing mesh files, the size of the picture next to the simulated vehicle and next to the KITI body of `footprint.yaml`, and whether the model with the picture is still the same vehicle. `--png` draws the robot in its colours from above, from both sides, from the front and from two corners (six views since v0.3.5), with the simulated collision shapes and the simulated LiDAR drawn over the flat views; the logo plates are drawn with their picture, laid on exactly as their mesh files say. `--yaw-deg`, `--xyz` try another placement, `--urdf` another description, `--sdf-out` writes the model text Gazebo would get. Result on 2026-12-16: 17 of 17 mesh files found (8.7 MB), 175 676 triangles in the picture, physics identical: YES. With the two logo plates of v0.3.5: 19 of 19 mesh files, 183 298 triangles, physics identical: YES.

### 14.7 What to keep in mind

- **The picture and the body Gazebo collides with are not the same shape.** The simulated chassis is 0.60 x 0.40 m (0.56 m over its four wheels) and 0.225 m high. The picture is 0.639 m long, 0.557 m wide over its six wheels and 0.60 m high (1.10 m with the flag). It reaches 2.5 cm further at the front and 1.3 cm at the rear, and everything above 0.225 m passes through obstacles without a contact in Gazebo. Since v0.3.4 the rectangle of the collision monitor is the outline of this picture (0.640 x 0.558 m, section 15); until v0.3.3 it was 0.711 x 0.508 m, larger than the picture at the front and rear and 2.5 cm narrower per side than the picture over the wheels. The costmap circle is 0.55 m in both.
- The simulated LiDAR stays at x 0.10, z 0.33 m: it now sits inside the drawn body, and its rays start there. On the real robot it is on the top cover (section 14.3). In this flat simulated world the height does not change the 2-D costmap. On the real robot a 2-D LiDAR at about 0.65 m does not see anything lower than that, and `lidar_x` of `guided_nav.launch` must be the real distance from the point whose position the Pixhawk reports.
- The GNSS antenna is not at the middle of the robot (the picture shows it at the front of the top cover). The Pixhawk reports the position of the vehicle correctly only if the antenna offset is set there (`GPS_POS1_X/Y/Z`); `footprint.yaml` assumes the reported point is the middle of the body.
- Decided by the user on 2026-12-16: the STL size is the real size, because the robot is printed from these files (section 15). Still open: the real width over the wheels (the wheel width is estimated), the real LiDAR and antenna positions, the place of the six parts that are not drawn.
- The picture has 175 676 triangles. Two windows with 3-D graphics (Gazebo and RViz) are heavy for the VM, which renders in software; in the afternoon runs of 2026-12-16 (section 13.8), three of the four with the Gazebo window open, the recorder saw the rover's GPS at 3.9 to 6.4 Hz, against 7.5 to 9.1 Hz in the morning runs. How much the picture adds to that is not measured yet. `gui:=false rviz:=true` shows the robot and all navigation data in RViz only.
- Run once in Gazebo and RViz on 2026-12-16 15:04 (section 15.6): both show the picture, no mesh error in the Gazebo or RViz log, the front of the picture is the front of the simulated vehicle. In Gazebo the blue fan of the simulated LiDAR (at z 0.33 m) cuts through the drawn body and hides its lower half from above: that is the ray display of the plain model, the real LiDAR sits on the top cover.
- Gazebo opens with its camera 45 m above the map, where the robot is a dot: in the World tab open Models, right-click `kiti_rover_sim` and choose Move To or Follow.
- Going back: do not pass `rover_model:=kiti`. To remove the feature completely, copy the backup files over the four changed ones.

## 15. Version 0.3.4 (2026-12-16): the body rectangle from the STL parts

The user's decision (2026-12-16 14:42): the size found in the STL files is the real size, because KITI is 3D-printed from these files and then assembled, so the footprint is taken from there. Until v0.3.3 the body was 28 x 20 in, the size given on 2026-12-15.

### 15.1 What changed

`config/nav/footprint.yaml`, the body rectangle of the collision monitor, measured from `base_link`:

| | until v0.3.3 | v0.3.4 | Where the new value comes from |
|---|---|---|---|
| front edge | +0.356 m | **+0.326 m** | front bumper, `Front_bamper.stl` (0.3254 m) |
| rear edge | -0.356 m | **-0.314 m** | rear bumper, `Rear_bamper_09.stl` (0.3131 m) |
| sides | ±0.254 m | **±0.279 m** | outer faces of the wheels: wheel centres at y ±0.256 m from `kiti.xacro`, wheel width 0.045 m **estimated** (no wheel STL; the wheel inertia in `kiti.xacro` gives about 0.040 m) |
| length x width | 0.711 x 0.508 m | **0.640 x 0.558 m** | |
| corner circle | 0.437 m | 0.429 m | |
| `base_link` | middle of the body | on the centre line above the middle axle, 6 mm behind the middle of the body | the origin of the KITI description; where the Pixhawk reports its position on the real robot is not known yet |

The printed shell alone is 0.477 m wide; the wheels stand out beyond it, so they are the sides of the rectangle. The same three numbers are in `collision.py` (`KITI_FRONT_M`, `KITI_REAR_M`, `KITI_HALF_WIDTH_M`, `kiti_footprint()`): the default of `collision_monitor.py` when no `~footprint` is given, and the body the fake world of `simworld.py` checks contacts with.

### 15.2 What did not change

- **`robot_radius` 0.55 m** of the two costmaps, the circle DWA drives with. Its rule still holds: 0.55 ≥ 0.429 (corner circle) + 0.10 (stop margin). So DWA chooses the same lines as in every run so far, and a passage narrower than 1.10 m still counts as closed.
- `escape_radius_m` 0.45 m (≥ 0.429), `stop_margin_m` 0.10, `slow_margin_m` 0.305, every DWA and supervisor setting.
- The simulated vehicle of `daga_simulation` (collision 0.60 x 0.56 m over its wheels): it is within 4 cm of the real length and 2 mm of the real width, and was not touched.
- `config/follower.yaml` and `scripts/offline_follow_test.py` (the v0.1 follower with its own avoidance, not used by `guided_nav`): they use the size of the simulated vehicle.

### 15.3 What it does

| Distance from `base_link` | until v0.3.3 | v0.3.4 |
|---|---|---|
| collision monitor stops (body + 0.10 m): front / rear / side | 0.456 / 0.456 / 0.354 m | 0.426 / 0.414 / 0.379 m |
| collision monitor halves the speed (body + 0.305 m): front / rear / side | 0.661 / 0.661 / 0.559 m | 0.631 / 0.619 / 0.584 m |
| DWA's limit, the costmap circle | 0.55 m | 0.55 m |
| gap left by DWA at its limit: beside / in front / behind | 0.30 / 0.19 / 0.19 m | 0.27 / 0.22 / 0.24 m |

- Beside the rover the half-speed zone now reaches 3.4 cm beyond DWA's circle (0.9 cm before). When DWA passes an obstacle or a wall at its limit, the collision monitor therefore halves the speed more often than before. That is the soft 1 ft rule with the true width; missions that run close to walls can take longer.
- In front the rover may come 3 cm closer before the monitor slows or stops it, because the front bumper really is 3 cm closer to `base_link` than the old rectangle said.
- The stop zone beside the rover (0.379 m) stays far inside DWA's circle (0.55 m), so a stop from the side is not expected in normal driving, as before.

### 15.4 Open points

- **The width depends on the wheel width, which is estimated** (4.5 cm). One measurement on the robot settles it: outer face of a left wheel to outer face of the right wheel. Each centimetre more is 5 mm more per side in `footprint.yaml`.
- The rectangle is right only if the point the Pixhawk reports is above the middle axle on the centre line (GNSS antenna offset set on the Pixhawk, section 14.7). Otherwise shift the x values.
- If a full foot beside the wheels is wanted as DWA's hard limit: `robot_radius` 0.59 (0.279 + 0.305, rounded up). Passages under 1.18 m then count as closed, and DWA drives different lines than in the validated runs, so the runs near walls and corners have to be repeated. Not done.

### 15.5 Checked, and not checked

Checked without a launch on 2026-12-16: `catkin_make` exit 0; 125 unit tests (the rectangle is the outline of the put-together robot within 2 mm, the costmap circle and the escape circle still hold it, the collision monitor cases with the new edges); glue check 4 of 4; `roslaunch --dump-params` of `guided_nav_sim.launch` and `guided_nav.launch` shows the new rectangle in `/collision_monitor/footprint` and `robot_radius` 0.55; `kiti_model_check.py` draws the rectangle round the picture (it is nowhere more than 1 mm larger).

**Not checked: no run with real MATLAB DAGA, none with an obstacle box and none on the robot with the new rectangle.** One replay near walls was run (section 15.6). All runs reported in sections 9 to 13 used 0.711 x 0.508 m in the collision monitor. DWA's lines do not depend on the rectangle, but the times and the slow-downs near obstacles can differ.

Going back: the files as they were before this change are in `~/backups/footprint_stl_2026-12-16_before/` (`footprint.yaml`, `costmap_footprint.yaml`, `guided_nav.yaml`, `collision.py`, `simworld.py`, `collision_monitor.py`, `guided_nav_supervisor.py`, `kiti_model_check.py`, `guided_nav_sim.launch`, both test files, `README.md`, `package.xml`). Only `footprint.yaml`, `collision.py`, `simworld.py` and `collision_monitor.py` change behaviour; the others are comments, labels, tests and the version.

### 15.6 Gazebo + SITL + RViz run with the KITI look and the new rectangle (2026-12-16 15:04, with the user's OK)

`roslaunch daga_guided_follower guided_nav_sim.launch rover_model:=kiti rviz:=true` with `route_csv:=` (the DAGA route of 08:12, cells (49,14) to (5,33) through the corner of cell (23,28), the route of section 13.7), `spawn_obstacle:=false`, `live_map:=false`. No MATLAB, nothing planned: a replay is a check of this package and of the simulator, not a DAGA run. The Gazebo window and RViz were both open, the user was watching and using them.

**The look:** the spawner logged `KITI picture: 25 parts of robot "kiti_look" on link base_link, 6 plain visuals removed. Physics, LiDAR and ArduPilot plugin: identical to the plain model (checked).` Gazebo and RViz both show the robot (screenshots in `~/to_windows/kiti_gazebo_rviz_run_2026-12-16.png`); no mesh error in the Gazebo client log or the RViz log; RViz `Global Status: Ok`. Seen from a camera placed ahead of the rover, the front band with the camera openings faces the direction of travel, and in Gazebo ground truth the direction of motion follows the body's +X over the whole drive (median difference 0.2 degrees, 95 % under 3.3): the picture is not mounted backwards.

**Speed of the VM with both windows:** simulation 0.61 x real time standing, 0.57 x while driving; Gazebo 3.4 to 5.5 frames per second, RViz 4 to 6; GPS and LiDAR messages 5.8 Hz (4.8 to 6.4) while driving; no stale-pose stop. The user's runs with the plain rover and the Gazebo window (section 13.8) had the GPS at 3.9 to 6.4 Hz, so the 175 676 triangles of the picture and RViz did not make the VM noticeably slower than it already is with the Gazebo window.

**The drive, beside the run of 11:49 (section 13.7: same route, same walls, plain rover, no window, old rectangle):**

| | 11:49: no window, 0.711 x 0.508 m | 15:04: KITI look, two windows, 0.640 x 0.558 m |
|---|---|---|
| Simulation speed | 0.91 x real time | 0.57 x real time |
| Result | `GOAL_REACHED` 0.35 m, 0 reroutes | `GOAL_REACHED` 0.34 m, 0 reroutes |
| Drive time, real / simulated seconds | 124.2 / 113.3 s | 201.6 / 115.6 s |
| Within 3 m of the corner of cell (23,28), simulated seconds | 19.6 s | 22.3 s |
| Standing still there (under 0.05 m/s), simulated seconds | 1.9 s, longest 0.5 s | 3.8 s, longest 1.0 s |
| `ROUTE_BLOCKED` at the corner (logged after a standstill of 1 s of real time with wall cells on the route line) | no (longest standstill 0.2 s by the supervisor's count) | yes (standstill 1.0 s), `ROUTE_CLEAR after 27.3 s`, no reroute request |
| Collision monitor there: body to the nearest LiDAR point, smallest / median | 0.28 / 0.32 m | 0.21 / 0.30 m |
| Collision monitor there: share of the status samples in `SLOW` | 14 of 35 | 24 of 58 |
| Collision monitor `STOP` | 0 | 0 |
| Rover centre to the nearest wall, smallest | 0.57 m | 0.52 m |
| True gap between the simulated body and a wall (Gazebo ground truth), smallest | 0.26 m | 0.23 m, no contact |
| Pixhawk pose against Gazebo ground truth, median / largest | 0.03 / 0.10 m | 0.035 / 0.08 m |

Reading it: the mission is as before. The rover came 5 cm closer to the wall at the corner, the body-to-wall distance of the collision monitor is 7 cm smaller (2.5 cm of that is the wider rectangle), and the share of `SLOW` is the same (41 % against 40 %). The rover hesitated longer at the corner (3.8 against 1.9 simulated seconds), which was enough for the `ROUTE_BLOCKED` line; it cleared by itself and no reroute was asked. Two things differ from 11:49 and this one run cannot separate them: the simulation was much slower (the nodes run in real time, `use_sim_time` is false, so a pause of 0.6 simulated seconds already counts as 1 s; the run of 09:49 at 0.71 x showed the same line with the old rectangle and the old walls, section 13.7), and the rectangle is 2.5 cm wider per side. **A run without windows with the new rectangle would separate them.**

Not shown by this run: an obstacle box, a blocked waypoint or goal, a reroute, real MATLAB DAGA.

### 15.7 A leftover ArduRover makes the rover drive the wrong way (found 2026-12-16 14:57)

The first attempt of this run, at 14:56, failed within 20 s: the rover turned away from the route, was 4.2 m off it and the replay ended with `FAILED` (in a replay a reroute request cannot be answered). The user, watching Gazebo, saw the robot go the wrong way.

Cause: the ArduRover SITL binary of the user's launch of 12:42 was still alive. It runs in its own terminal window, outside `roslaunch`, and can survive when a launch does not end with Ctrl+C. `sim_vehicle.py` prints `Killing tasks` at every start but kills only processes of its own session, so the old one kept TCP 5760 and UDP 9003. The new launch's MAVROS and the Gazebo plugin therefore talked to the OLD simulated Pixhawk, whose heading and position estimate belonged to the earlier mission.

Signs in the log: the rover is armed and in GUIDED about 5 s after the spawn (with a fresh SITL it took 70 s in the run of 15:04), `FCU: EKF3 IMU0 switching to compass ...` every 16 s, `LATLON_CHECK ... agree within 0.32 m` instead of 0.01 m, `STOP stale pose` again and again, an early `REROUTE_NEEDED off_path`.

**Before every launch:** `pgrep -x ardurover` must print nothing. If it prints a number, close the old ArduRover terminal window (or `kill -9 <that number>`), then launch. `guided_nav_sim.launch` does not check this itself.

## 16. Version 0.3.5 (2026-12-16): the KITI logo on both side walls

Asked for by the user on 2026-12-16 15:18: the logo `Kiti-Logo.png` on the two sides of the robot body in the 3-D model, in the middle of each side, so that it is seen from both sides while the robot drives.

The first version (15:48) was a white plate of 0.36 x 0.18 m with the logo on it. The user's word at 15:49: the logo is much too large, make it at least 50 % smaller, and it must be see-through: no white and no other background behind it, only the logo itself on the colour of the body. This section describes the second version, which does that. The files of the first one are in `~/backups/kiti_logo_2026-12-16_v1_white_36cm/`.

### 16.1 What it is

Two more visuals in `urdf/kiti_look.urdf`, `logo_left` and `logo_right`, one on each side wall of the printed body. **Display only, like the rest of the KITI look (section 14.1):** no mass, no collision shape, the simulated LiDAR does not see it, the body rectangle of `footprint.yaml` and every navigation setting are as in v0.3.4. The logo is shown only with `rover_model:=kiti`; without it the launch is as before.

**No background, by leaving it out.** Each visual is a thin sheet on the wall, made of squares of 2 mm. Only the squares that hold a piece of the drawn logo exist. Where the user's logo file is see-through (round the logo, between the letters, between the lines) there is no square at all, so there the wall of the body itself is seen, in its own colour and its own shading. This does not depend on a viewer blending a see-through picture, which neither Gazebo nor RViz does for these files (section 16.4).

| | |
|---|---|
| Place | middle of each side wall: centre at x 0.011 m, z 0.344 m in `base_link`, which is the middle of the printed shell (`Front_part_01` + `Body_rear_02`: x -0.289 .. 0.311, z 0.104 .. 0.584 m) |
| Size | the drawn logo, first to last coloured pixel, is 0.16 m long and 0.08 m high. In whole squares the plates reach x -0.070 .. 0.092, z 0.303 .. 0.385 m (0.162 x 0.083 m). In the first version the drawn logo was 0.32 x 0.16 m on a white plate of 0.36 x 0.18 m, so the logo is now half as long and half as high |
| What exists | 1906 squares on the left wall and 1905 on the right, of the 3403 (83 x 41) the whole picture would need: 56 %. The rest is not there |
| On the wall | 2.0 mm outside it. The wall is upright but not straight: 235.3 mm from the centre line at the rear part, turning in to 228.8 mm at the front end of the logo, and the squares follow it column by column. Outermost point: 237.3 mm from the centre line; the wheels reach 278.5 mm |
| Clear of | the wheels (their top is at 0.154 m, the logo starts at 0.303 m) and the flag holder on the right wall (starts at 0.482 m, the logo ends at 0.385 m) |
| Reading direction | correct from outside on both sides: on the right wall the left end of the logo (the little robot) is towards the rear of the vehicle, on the left wall towards the front. The picture is not mirrored on either side, so the two cut-out shapes are not mirror images of each other |
| Edges of the letters | a square at the edge of a letter is partly logo, partly nothing drawn. The picture has the colour of the body part behind the logo (`Body_rear_02`, 204 204 199) under its see-through pixels, and the plate is lit like that part (same ambient, diffuse and shine), so that rim of at most 2 mm has the look of the wall. Worked out for the sun of `map1.world`: the plate's facets are within 0.62 degrees of the wall's, the largest brightness difference is 0.9 of 255. In the run of 16:17 no rim can be told from the wall in either viewer (section 16.5) |

### 16.2 Files

New, all in this package (nothing inside `kiti_description` was changed; its `Kiti-Logo.png` is only read):

| File | Role |
|---|---|
| `meshes/kiti_logo.png` | the picture on the plates, 1024 x 512, with a see-through channel (RGBA): the drawn part of the user's logo (pixels x 324..1835, y 164..917 of 2160 x 1080) with a small free rim. As see-through as the user's file; under the see-through pixels the colour is the body colour, never white |
| `meshes/kiti_logo_left.dae`, `meshes/kiti_logo_right.dae` | the two plates (Collada, metres, written in `base_link`), 3812 and 3810 triangles |
| `src/daga_guided_follower/kiti_logo.py` | no ROS: finds the side wall (`side_surface`), builds the squares on it and keeps those with a piece of the logo (`plate`, `logo_plate`), writes the Collada text (`dae_text`), makes the picture (`logo_texture`, needs python3-pil) |
| `scripts/kiti_logo_make.py` | the tool that writes the three files above |

Changed (the files as they were before any logo are in `~/backups/kiti_logo_2026-12-16_before/`): `urdf/kiti_look.urdf` (the two visuals and a note), `src/daga_guided_follower/kiti_model.py` (reads simple Collada files next to STL; a part that brings its own picture gets no colour in the Gazebo model; a missing picture file counts as a missing mesh), `scripts/kiti_model_check.py` (six views, pictures drawn), `test/test_kiti_model.py`, `CMakeLists.txt` (installs `meshes/` and the tool), `package.xml` (0.3.5), this file. Not changed: the spawner `sim_spawn_kiti_rover.py`, every launch file, the RViz configuration, every navigation file.

### 16.3 To move, resize or replace the logo

```bash
rosrun daga_guided_follower kiti_logo_make.py                        # as it is now
rosrun daga_guided_follower kiti_logo_make.py --width 0.12           # smaller: the drawn logo 12 cm long
rosrun daga_guided_follower kiti_logo_make.py --width 0.12 --z 0.40  # smaller and higher
rosrun daga_guided_follower kiti_logo_make.py --logo ~/new_logo.png  # another picture with a see-through background
```

`--width` is the length of the drawn logo in metres; the height follows from the picture. The tool traces the wall again, takes the colour of the body part behind the logo from the URDF and writes the three files; the URDF does not have to be edited. The `<origin>` of the two visuals must stay zero: the plates are written in `base_link` because they follow the bend of the wall at their place. Run the tool again after a change of the body colour in the URDF, otherwise the rim of the letters keeps the old colour. After a change, `test_files_are_what_the_tool_makes_for_this_urdf` fails until `LOGO_CENTRE_X`, `LOGO_CENTRE_Z` and `LOGO_WIDTH_M` in `kiti_logo.py` say the same as the files; a logo longer than 0.18 m also fails the test that holds the user's "at least 50 % smaller".

A logo picture without a see-through background (a JPG, or a PNG with a white page) would come out as a full rectangle again: the tool keeps what the file draws.

### 16.4 How Gazebo and RViz read the plates

Read in the source code of both (Gazebo classic 11 `ColladaLoader.cc`, `Material.cc`, `rendering/Visual.cc`; RViz `mesh_loader.cpp`, `robot_link.cpp`), and the two plate files were then loaded on the VM without starting either viewer: with Gazebo's own loader (`libgazebo_common` 11.15.1), and with assimp 5.0.1, the library RViz reads Collada files with, using RViz's import flags and its rule for the root node:

- Both give the same triangles (3812 left, 3810 right) at the same place (x -0.0699 .. 0.0919, 0.2308 .. 0.2373 m from the centre line, z 0.3025 .. 0.3855 m), not turned (Gazebo ignores `<up_axis>`, RViz drops the turn that assimp adds for it), with outward normals.
- Both find the picture next to the `.dae` file, flip its v coordinate the same way, and read the same material: white ambient and diffuse under the picture, shine 0.125 0.125 0.128, which times the body colour is the 0.1 of a plain part.
- The rear, low end of the left plate carries the right, bottom part of the picture, and of the right plate the left, bottom part: the logo is not mirrored on either side.
- **Neither viewer blends the see-through channel of the picture.** Gazebo turns blending on only for a material whose own colour is see-through; RViz only when the diffuse colour of the file is. For these files both draw the colours of the picture as they are, opaque. That is why the background is left out as geometry, and why the picture carries the body colour under its see-through pixels.
- Gazebo: the two plates get **no `<material>`** in the spawned model. With an SDF colour Gazebo makes a new plain material for a visual that has none of its own and the picture is lost. RViz keeps the material of a mesh file whenever it has one.
- Gazebo splits the number lists of a Collada file at every single blank, so the files have exactly one blank between numbers and no line break inside a list.

### 16.5 Checked, and not checked

- Unit tests: 57 for the look (20 of them for the logo), 145 in all, pass. Those of the logo cover the Collada reader and writer, the squares on a toy box (flat and bent wall, the cut-out, the size of the drawn logo), and the real files: in the middle of both walls, the drawn logo 0.16 m long and at most half of the first version, 1.5 to 2.5 mm off the wall wherever a square exists, outward facing, reading direction, every square holds a piece of the logo and no piece is missing, nothing at places where the logo file is see-through, the picture see-through with the body colour under it, the right way up and made from the user's file.
- Each of these was tried against 22 deliberately wrong logos (the old size, 0.19 m, 5 cm forward, 4 cm higher, 7 mm off the wall, 1 mm inside it, a full sheet without cut-out, a rim of background kept round the letters, white under the see-through pixels, a picture without a see-through channel, plate or picture mirrored or upside down, inside out, no shine, and others): every one was caught.
- `kiti_model_check.py`: 19 of 19 mesh files, physics of the simulator model identical to the plain model: YES. Its drawing shows the logo on both sides, small, readable from both, with the wall between the letters.
- `roslaunch --nodes` for all five launch files, and for `guided_nav_sim.launch rover_model:=kiti rviz:=true`: exit 0, the node list is as in v0.3.4.
- **Seen on screen in one Gazebo + SITL + RViz run, 2026-12-16 16:17 to 16:24** (the user's OK; `rover_model:=kiti rviz:=true gui:=true`, a recorded DAGA route replayed, no MATLAB). Gazebo: the logo is on both side walls and reads the right way round on both, with the rover standing and driving; only the logo is drawn, the wall shows between the letters, and no rim of the squares can be told from the wall, also from 0.3 m. RViz: the same on both sides (looked at with a second RViz of the test, the package's configuration with the camera beside the robot; the view of the package's own configuration is from behind, 7 m away, where the side walls are hardly seen). No mesh or picture error in the launch log. The line of text under the letters is readable from close by and too small to read from 2 m, as it would be on the robot. By-products of the run: `GOAL_REACHED` 0.35 m, 0 reroutes, simulation at 0.53 x real time.
- Not checked: the logo from far away (a view of the whole map), where a plate 2 mm off the wall could flicker. Nothing of that kind was seen up to 2 m.

### 16.6 What to keep in mind

- In Gazebo the blue fan of the simulated LiDAR is drawn at z 0.33 m (section 14.7), which is inside the height of the logo (0.303 .. 0.385 m). Seen from above, the see-through blue lies over the wall below 0.33 m, so over the lower third of the logo. Seen from the side at the robot's height it is a line across the logo. RViz does not draw the fan. Seen in the run of 16:17: from above the blue lies over the lower part of the logo and over the body below it; with the camera at the height of the beam it is one thin line across the logo. Hiding the fan for `rover_model:=kiti` is possible (it is drawn only because the sensor of the plain model has `<visualize>true`), but it has not been asked for and is not done.
- The logo is a picture on the model only. Nothing is assumed about a logo on the real robot.
- Going back: remove the two `logo_*` visuals from `urdf/kiti_look.urdf`, or copy the backup files over the changed ones.

## 17. Version 0.3.6 (2026-12-16): colours as in the pictures of the robot, honeycomb wheels

**DISPLAY ONLY**, like sections 14 and 16: nothing here has mass, collides, is seen by the LiDAR or is read by navigation. `rover_model:=box` (the default) is untouched. No file of `kiti_description` was changed.

Asked for by the user on 2026-12-16: "you coloured only the upper part, the lower part is coloured too; see in this picture which colour is where" (`kiti_description/One.3.24.jpg`), and then: the wheels in the honeycomb style of a scooter tyre they linked, in the exact size the 3D model already has.

### 17.1 Colours

Read from the user's two pictures, `One.3.24.jpg` (front and left side) and `Figure 1.jpg` (front and right side):

| Where | Colour | How it is done |
|---|---|---|
| top cover, front light / camera band | blue | as before, now `0.04 0.56 0.83` (measured against the body grey in both pictures; was `0.13 0.5 0.82`) |
| **band round the lower part of the body shell** | the same blue | new visual `paint_lower_band` (see below) |
| body shell above it, wall of the wheel recess | grey `0.8 0.8 0.78` | unchanged |
| both bumpers | the body grey | were a lighter white; in both pictures they are within 4 % of the body |
| **the two lower front lights** | dark | new: the user's `Front_bottom_13_right.stl` (left side of the robot: the file names are as seen from the front) and `Front_bottom_13_left.stl` |
| logo | in the middle of the GREY wall | moved up from z 0.344 to 0.395 m (same length, 0.16 m) |

**The lower band.** It is the lower part of the two shell files, and an STL file has one colour. So the blue is a thin part of its own, `meshes/kiti_paint_lower_band.stl` (1727 triangles, 0.126 m2): a copy of the blue pieces of the shell's outer skin, 1 mm outside it, like paint. The shell files are drawn whole as before. Where it is (`src/daga_guided_follower/kiti_paint.py`, tool `scripts/kiti_paint_make.py`):

* front, between and under the two lower lights: from the lower edge up to the line that the shell's own drawing has there (the triangles of the STL end at it);
* front corners, sides, rear: the outer skin below the height of the lights' outer tips, z 0.222 m (triangles are cut there);
* only the skin: the wall above the wheels is set back by about 12 mm (the wheel recess, with the speaker holes) and stays grey, so on the sides the band is a stripe of about 3 cm over the recess that goes down to the lower edge before and behind it.

**Assumed, not seen:** the REAR is on neither picture. There the band is drawn like at the front (full height, the two red back lights in it).

The two lower lights were "not drawn, place unknown" until now. Their place was found by fit: both sit in the two openings of the shell, their glass 2.0 mm proud of the skin all over; the left file is the mirror image of the right one and is turned round Y.

The logo was in the middle of the whole shell. With the lower part blue that is no longer the middle of what one sees as the wall; both pictures have it in the middle of the grey. To put it back: `LOGO_CENTRE_Z = 0.344` in `kiti_logo.py`, then `rosrun daga_guided_follower kiti_logo_make.py`. At 0.395 m the logo is also clear of the simulated LiDAR's fan at 0.33 m (section 16.6).

### 17.2 Honeycomb wheels

The six plain cylinders are now honeycomb tyres as the pictures of the robot show them: a tyre with a round crown and two rows of 24 round holes in each side wall, the outer row standing between the holes of the inner one, on a dished hub (`src/daga_guided_follower/kiti_wheel.py`, tool `scripts/kiti_wheel_make.py`). The linked shop page could not be opened from the VM (HTTP 503), so the design follows the wheels in the user's own two pictures.

* **Size unchanged** (the user's word): outer radius 0.0768 m on the centre line (from `kiti.xacro`), width 0.045 m at the side walls. The outline of the robot, `footprint.yaml` and the 0.55 m circle of DWA are unchanged. The width of the real tyre is still an assumption (section 15).
* Three files, each shown six times: `kiti_wheel_tire.stl` (dark grey rubber), `kiti_wheel_holes.stl` (the inside of the holes, black), `kiti_wheel_hub.stl` (dark). The holes are a part of their own because without shadows (this Gazebo world and RViz draw none) the bottom of a hole is lit exactly like the wall round it and would not be seen.
* A likeness, not the maker's drawing: the holes are pockets 8 mm deep, not through-holes; the tread is smooth; the hub is a guess from the pictures. The wheels of the picture do not turn (they never did).

### 17.3 The offline picture

`scripts/kiti_model_check.py --png` now draws with a depth buffer (every pixel shows the nearest surface) instead of painting triangles from far to near. A layer of paint 1 mm on a wall is drawn on the wall and behind whatever stands in front of it; the logo no longer needs a special rule.

### 17.4 Checked, and not checked

Checked without a launch, 2026-12-16:

* `catkin_make` exit 0; 166 unit tests OK; glue check 4 of 4; all launch files parse, also with `rover_model:=kiti rviz:=true`.
* `kiti_model_check.py`: 40 of 40 mesh files found, 256 457 triangles, outline of the robot unchanged, physics identical to the plain model: YES (6 plain visuals removed, 42 KITI parts added).
* Gazebo's own mesh loader (the library, no window) reads the four new STL files: triangle counts and sizes as written, stored normals on the side of the winding for every triangle.
* The three tools write byte-identical files again; the tests compare the files of `meshes/` with what the code makes.
* Wrong versions given to the tests on a copy of the package: 36 for the colours (paint in the wall, too high, recess painted, no rear, no side stripe, mirrored, inside out, seams torn, wrong colour, moved, missing, lights swapped or pushed in, bumper white, two blues, logo at the old height, eight code changes, four drawing changes) and 6 for the wheels (smaller, moved, as black as its holes, rows not staggered, a side wall inside out, another hole count). All caught; one (a material no part uses) only after its test was corrected.
* Offline drawings next to the two pictures.

**Seen in one Gazebo + RViz run (2026-12-16 17:57, `rover_model:=kiti`, software rendering, about 0.5 x real time):** the blue lower band, the dark lower lights, the grey bumpers, the logo at its new height and the honeycomb wheels (holes and hub) look the same in Gazebo and in RViz, from both sides, front and rear, from 0.7 m to 1.6 m and from 4 m above. No speck or grey patch on the band, no mesh or texture error in the launch log. The dotted patch in the grey recess beside each front wheel is the perforation of the user's own shell STL.

**The replayed mission of that run did not reach the goal:** `FAILED reason=matlab_failed_1` after 30.9 m of 51.6 m. The rover stood 0.24 m from the wall corner before waypoint 9 for 22.8 s, asked for a reroute, and a replay has no MATLAB to answer. The same route passed that corner in the 16:17 run after creeping for 20 s (2 s under the limit). No navigation file changed between the two runs and the LiDAR is a CPU ray sensor (it sees collision shapes, not the look), so this is the tight corner again, not the look.

**Not checked:** the 1 mm paint from far away on a real graphics card, the real robot's rear, the real tyre width.

### 17.5 Files

New: `src/daga_guided_follower/kiti_paint.py`, `kiti_wheel.py`, `scripts/kiti_paint_make.py`, `kiti_wheel_make.py`, the four STL files in `meshes/`. Changed: `urdf/kiti_look.urdf`, `src/daga_guided_follower/kiti_logo.py` (one number), the two logo plates, `scripts/kiti_model_check.py` (drawing), `test/test_kiti_model.py`, `CMakeLists.txt`, `package.xml` (0.3.6), this file. As they were before: `~/backups/kiti_colour_2026-12-16_before/`. Not changed: the spawner, every launch file, the RViz configuration, `footprint.yaml`, every navigation file.
