DAGA_plan.m: অবস্টাকল থেকে নির্দিষ্ট দূরত্ব, DAGA-র নিজের ভিতরে (2026-12-17)

মূল কথা
- ক্লিয়ারেন্স এখন DAGA_plan.m-এর ভিতরেই। DAGA-র আউটপুটই ফাইনাল রাউট: পরে কোনো cleanup
  (daga_finalize_route) নেই, আলাদা band গ্রিডও নেই।
- Q-learning/ACO, GA, সব প্যারামিটার আর fitness (length + smoothness) একই আছে। নিয়মটা শুধু DAGA-র
  তিনটা ধাপে বসানো:
  1. Stage 1 (Q-learning/ACO): ant একটা move নেয় তখনই, যখন সেই move-এর লাইন অবস্টাকল থেকে ক্লিয়ারেন্স
     রাখে (diagonal-এ কোনা না কাটার আগের নিয়মও আছে)। না রাখলে ant একই ঘরে থাকে, reward -1, আগের মতোই।
  2. Stage 2 GA mutation: repair শুধু ক্লিয়ারেন্স রাখা ঘর দিয়ে করে, আর নতুন প্রতিটা ধাপ ক্লিয়ারেন্স রাখলে
     তবেই mutation নেয়। আগে শুধু ঢোকানো ঘরটা দেখত, তাই রাউট কোনা ছুঁয়ে যেতে পারত (পাবলিশ করা
     ভার্সনে Octave-এ ৩টা রাউটের ২টাতে দূরত্ব 0 এসেছিল)।
  3. Smoothing (GenerateSmoothPath): একটা waypoint বাদ দেয় শুধু যদি নতুন সোজা লাইন ক্লিয়ারেন্স রাখে
     (আগে: মাঝের rectangle খালি হলেই)।
  Selection আর crossover একদম আগের মতো।
- দূরত্ব মাপা হয় রাউটের লাইন (রোবটের মাঝখান) থেকে অবস্টাকলের সবচেয়ে কাছের কিনারা পর্যন্ত। রাউট কখনো
  কোনো অবস্টাকলের কোনা ছোঁয় না।
- 0 বা "পাবলিশড" মোড নেই। ক্লিয়ারেন্স 0 বা ঋণাত্মক দিলে error দেয়।

সেটিং (একটাই জায়গায়: daga_runtime_settings.m, দুটো স্ক্রিপ্টই এটা পড়ে)
    rt.routeClearanceM = 0.762;   % মিটারে, 0-র বেশি যেকোনো মান
  অথবা রোবটের সাইজ থেকে (rt.routeClearanceM না থাকলে বা [] হলে এটা নেয়):
    rt.robotDiameterM = 0.85;     % KITI: 0.64 x 0.56 m বডির চারপাশে প্রায় 0.85 m
    rt.robotBodyGapM  = 0.3048;   % বডির কিনারা থেকে অবস্টাকল পর্যন্ত যত ফাঁক চান
                                  % ক্লিয়ারেন্স = 0.85/2 + 0.3048 = 0.730 m
  কিছুই না লিখলে 0.762 m (2.5 ft)।
  উদাহরণ:  ছোট রোবট 1 ft = 0.305 | 1.5 ft = 0.457 | 2 ft = 0.610 | 2.5 ft = 0.762 |
           বড় রোবট বা আউটডোর 1.0, 1.5, 2.0 ...

কী কী হয়
- Goal ক্লিক করার ম্যাপে যে ঘর সেটিংয়ের চেয়ে অবস্টাকলের কাছে, সেটা হালকা ধূসর। সেখানে goal ক্লিক করলে
  আবার ক্লিক করতে বলবে।
- রোভার (start) নিজেই সেটিংয়ের চেয়ে কাছে থাকলে DAGA সবচেয়ে ছোট পথে সেখান থেকে বের হয় (start/goal
  exception); সেই লেগটা প্রিন্টে আলাদা করে দেখায়, বাকি রাউট সেটিং রাখে।
- সেটিং রেখে কোনো রাউট না থাকলে DAGA প্রায় 1 s-এ থেমে যায় (error id DAGA:noSafeRoute):
    Initial: "NO SAFE ROUTE", কিছুই upload হয় না। অন্য goal বা ছোট rt.routeClearanceM দিন।
    Reroute: MATLAB পাঠায় FAILED_<id>_NO_SAFE_ROUTE। VM এটাকে আগের যেকোনো DAGA FAILED-এর মতো
             REROUTE_FAILED ধরে (রোভার থামে)।
- Reroute-এ দূরত্ব মাপা হয় দেয়াল থেকে আর অস্থায়ী অবস্টাকল থেকে; অবস্টাকলকে তার GPS জায়গায় তার
  radius-এর বৃত্ত ধরা হয় (VM পাঠায় 1.0 m)।
- প্রতিটা ক্লিয়ারেন্সের experience replay আলাদা ফাইলে, যেমন
  outputs/Map1/experience_replay_map1_50_clear076cm.mat। DAGA ফাইলের ভিতরেও ক্লিয়ারেন্স লিখে রাখে;
  অন্য ক্লিয়ারেন্সের ফাইল পেলে "made with another clearance. Starting fresh." বলে নতুন করে শুরু করে।
  প্রথম রানে "Starting fresh" দেখানো স্বাভাবিক।
- MAT ফাইলে info.clearance সেভ হয়: settingM, legGapM (প্রতিটা লেগের দূরত্ব), smallestGapM,
  exceptionCells, usableMask।

zip-এ কী আছে
  আপডেট: DAGA_plan.m, DAGA_initial_mission_ros.m, daga_ros_reroute_server_integrated.m
  নতুন:   daga_route_clearance_setting.m (সেটিং পড়ে), daga_cell_clearance.m (goal ম্যাপের ধূসর ঘর,
          DAGA-র একই নিয়ম), test_daga_route_clearance.m
  daga_plan_clearance.patch: পাবলিশ করা DAGA_plan.m আর ১৭ ডিসেম্বরের cleanup ভার্সনের দুটো স্ক্রিপ্টের
          সাথে হুবহু পার্থক্য
  daga_plan_clearance_routes.png: map1-এ কয়েকটা সেটিংয়ে রাউটের ছবি

কীভাবে বসাবেন (Windows, MATLAB ফোল্ডার, যেখানে DAGA_plan.m আছে)
1. ব্যাকআপ: ওই ফোল্ডারের DAGA_plan.m, DAGA_initial_mission_ros.m, daga_ros_reroute_server_integrated.m
   অন্য ফোল্ডারে কপি করে রাখুন (আগের band zip বসিয়ে থাকলে daga_route_clearance_setting.m আর
   test_daga_route_clearance.m-ও)। পাবলিশ করা রেজাল্ট আবার চালাতে এই ব্যাকআপের DAGA_plan.m লাগবে।
2. zip-এর ৬টা .m ফাইল ওই ফোল্ডারে কপি করে replace করুন।
   - বড় দুটো স্ক্রিপ্ট ১৭ ডিসেম্বরের cleanup zip-এর ভার্সনের উপর বানানো। এর পরে আপনি নিজে এ দুটোতে কিছু
     বদলে থাকলে replace করবেন না; daga_plan_clearance.patch-এর + লাইনগুলো হাতে যোগ করুন।
   - daga_finalize_route.m, daga_clearance_grid.m (আগের zip-এর) আর কেউ ডাকে না; রেখে দিলেও সমস্যা নেই।
   - daga_map_config.m আর daga_runtime_settings.m zip-এ নেই, আপনার Windows কপিই থাকবে।
3. চাইলে daga_runtime_settings.m-এ rt.routeClearanceM = ...; লাইনটা যোগ করুন (না দিলে 0.762)।
4. MATLAB-এ আগে চালান (ROS বা রোবট লাগে না, কয়েক মিনিট):
       test_daga_route_clearance
   শেষে ALL CHECKS PASSED আসবে। Part 2 আর 3 আপনার rt.routeClearanceM দিয়েই চলে।
5. তারপর আগের মতোই: DAGA_initial_mission_ros, এরপর daga_ros_reroute_server_integrated। নতুন লাইন:
       Route clearance     : 0.762 m (2.50 ft) from the route line, rt.routeClearanceM
       Route clearance check: setting 0.762 m (2.50 ft)
         leg  1 : 1.509 m ...
         smallest gap 0.814 m -> OK

map1-এ যাচাই (Octave 8.4-এ এই DAGA_plan.m, শুধু প্ল্যানিং; রোবট বা Gazebo চালানো হয়নি)
  সংখ্যা = রাউট লাইন থেকে দেয়াল/অবস্টাকলের সবচেয়ে কম দূরত্ব, রাউটের দৈর্ঘ্য, waypoint
  Initial [49,11] -> [2,29]
    1 ft (0.305 m)                 0.48 m, 53.5 m, 5 WP
    1.5 ft (0.457 m)               0.48 m, 53.5 m, 5 WP
    2 ft (0.610 m)                 0.69 m, 54.3 m, 5 WP
    2.5 ft (0.762 m), seed 1 / 2   0.81 / 0.78 m, 54.4 / 54.4 m, 5 WP
    রোবট 0.85 m + 1 ft (0.730 m)   0.75 m, 54.2 m, 4 WP
    1.5 m                          1.50 m, 57.1 m, 5 WP
  Initial [2,29] -> [48,10]
    1.5 ft 0.56 m, 53.4 m | 2.5 ft 0.95 m, 55.4 m | 1.5 m 1.50 m, 56.4 m
  রোভার দেয়ালের পাশে [40,8], 2.5 ft: প্রথম লেগ 0.50 m (exception), বাকি >= 0.86 m
  Reroute, 2.5 ft, 1 m অবস্টাকল
    বাম করিডোরের মাঝে [35,11]      0.78 m, 46.8 m
    বাম করিডোরে একপাশে [36.4,11.6] 0.92 m, 48.4 m
    আড়াআড়ি করিডোরে [22,21.4]      0.78 m, 28.1 m
    উপরের 4 m করিডোরে [8,28.5]     NO SAFE ROUTE, 1.1 s-এ (জায়গাই নেই)
  প্রতিটা রাউট আলাদা Python কোডে লাইন বরাবর ঘন পয়েন্টে মেপেও একই সংখ্যা এসেছে (তফাত < 1 mm)।
  সময়: Octave-এ 70-125 s, পাবলিশ করা DAGA_plan.m একই মেশিনে 70-105 s। MATLAB-এ দুটোই কম লাগবে।
  আজকের Gazebo রানের প্ল্যানে দূরত্ব ছিল 0.528 m আর 0.570 m।

map1-এ কোন মান চলে (initial, দুই দিকেই)
  0.305 থেকে 1.5 m: রাউট পাওয়া যায়।
  1.75 থেকে 2.5 m: goal [2,29] উপরের 4 m করিডোরে, সেটা সেটিংয়ের চেয়ে দেয়ালের কাছে, তাই goal ক্লিকে
                   ধূসর দেখাবে (খোলা জায়গার goal চলবে)।
  3.0 m: কোনো রাউট নেই (NO SAFE ROUTE)।
  নিয়ম: 1 m গ্রিডে W m চওড়া প্যাসেজ দিয়ে সর্বোচ্চ প্রায় W/2 - 0.5 m (W জোড়) বা W/2 m (W বিজোড়)
  ক্লিয়ারেন্স রাখা যায়। যেমন 4 m করিডোরে 1.5 m।

পেপারের জন্য
- DAGA-র তিনটা অংশ (Q-learning, ACO pheromone, GA) আর সব প্যারামিটার একই; বদলেছে শুধু কোন move/লাইন
  বৈধ। তাই রাউটের দৈর্ঘ্য, waypoint, সময় পাবলিশ করা ফলাফল থেকে আলাদা হবে; প্রতিটা ফলাফলের সাথে
  ক্লিয়ারেন্স সেটিংটা লিখুন।

সীমা
- এটা প্ল্যান করা রাউটের দূরত্ব। চালানোর সময় রোবট লাইন থেকে সরে (আজকের রানে মোড়ে 0.15 থেকে 0.27 m),
  তাই চলার পথে দূরত্ব কিছুটা কম হতে পারে।
- ম্যাপের কিনারাকে দেয়াল ধরা হয় না (আগেও ধরত না)।
- দুটো স্ক্রিপ্ট শুধু syntax-check করা হয়েছে; ROS আর MATLAB ছাড়া এখানে চালানো যায়নি। DAGA_plan.m আর
  নতুন helper ফাইলগুলো Octave-এ চালিয়ে টেস্ট করা।

==========================================================================================
সংযোজন, 2026-12-22: route কোথা থেকে এল তা DAGA_plan.m নিজেই জানায় (শুধু reporting)
==========================================================================================
DAGA_plan.m-এর info-তে তিনটি নতুন field যোগ হয়েছে। Planning-এর কোনো ধাপ, কোনো parameter, কোনো
error message বদলায়নি; নতুন লাইনগুলো কোনো random number টানে না।

  info.routeSource            ফেরত দেওয়া route-এর উৎস:
                                'ga'               GA-র রেকর্ড করা সবচেয়ে ছোট route (স্বাভাবিক অবস্থা)
                                'ga_next'          সবচেয়ে ছোটটি শেষ clearance check-এ বাদ পড়েছে, তাই পরের GA route
                                'stage1'           GA কোনো route রেকর্ড করেনি, তাই Stage 1-এর best route
                                'stage1_smoothed'  কোনো GA route clearance রাখেনি, তাই smooth করা Stage 1 best route
  info.usedStage1Fallback     'stage1' বা 'stage1_smoothed' হলে true
  info.gaPopulationFallback   গড় দৈর্ঘ্যের band-এ কোনো Stage 1 route না থাকায় গড়ের সবচেয়ে কাছের
                              route দিয়ে GA population তৈরি হলে true

দুটি mission script বদলায়নি। তারা আগে থেকেই পুরো info সংরক্ষণ করে, তাই নতুন field নিজে থেকেই MAT
ফাইলে যায়।

ফাইল
  DAGA_plan.m                     নতুন (906 লাইন, md5 3a405dd7ac88be1fa64b4a735803eead)
  daga_plan_fallback_flag.patch   আগের DAGA_plan.m (885 লাইন, md5 e11438d0259f9cdc6840c1bba1a7960c)
                                  থেকে হুবহু পার্থক্য
  পাবলিশ করা planner ফিরে পেতে: আগে daga_plan_fallback_flag.patch উল্টো করে প্রয়োগ করুন (আগের ফাইল
  পাওয়া যায়), তারপর daga_plan_clearance.patch উল্টো করে (পাবলিশ করা DAGA_plan.m, 578 লাইন,
  md5 75e7962da4bd436c00f9bfda72b1268b)। দুটি ধাপই md5 দিয়ে মিলিয়ে দেখা হয়েছে।

যাচাই (GNU Octave 8.4, আলাদা কপিতে; MATLAB-এ এখনো নয়)
  - একই seed-এ পুরনো ও নতুন ফাইল হুবহু একই route দেয়: ছোট grid-এ চার ধরনের call-এ, এবং Map 1-এ
    mission-এর setting-এ ([49,11] থেকে [2,29], 5 waypoint, 54.44 m, routeSource 'ga')।
  - gaIterations = 0 দিলে routeSource 'stage1' ও usedStage1Fallback true আসে;
    populationDistanceThreshold = 0 দিলে gaPopulationFallback true আসে।
  - test_daga_route_clearance নতুন ফাইল দিয়ে: ALL CHECKS PASSED।

Windows-এ বসানো (MATLAB যে ফোল্ডার থেকে চলে)
  1. সেই ফোল্ডারের DAGA_plan.m-এর backup রাখুন।
  2. এই ফোল্ডারের DAGA_plan.m সেখানে কপি করে replace করুন। অন্য কোনো ফাইল বদলাতে হবে না।
  3. MATLAB-এ চালান:  test_daga_route_clearance      (শেষে ALL CHECKS PASSED আসবে)
  4. একটি planning call-এর পরে দেখুন:  info.routeSource   (স্বাভাবিক অবস্থায় 'ga')


সংযোজন, 2026-12-22 (2): Fixed goal, click ছাড়া (ডিফল্টভাবে বন্ধ)
==========================================================================================
Thesis-এর data run-এ প্রতি map-এ একটিই goal থাকে। প্রতিবার click করলে ভুল cell-এ পড়তে পারে, তাই
goal এখন setting থেকে দেওয়া যায়। ডিফল্টভাবে এটি বন্ধ: কিছু না বদলালে সবকিছু আগের মতোই চলে।

Setting (daga_runtime_settings.m-এর শেষে)
  rt.useFixedGoal = false;      false (ডিফল্ট) = আগের মতো map-এ GOAL click
                                true           = GOAL click লাগবে না; rt.mapId-এর goal নিচের
                                                 rt.fixedGoalRC থেকে নেওয়া হবে
  rt.fixedGoalRC  = [ 2 29 ;    Map 1   [row col]
                      2 31 ;    Map 2
                      3 22 ];   Map 3
  প্রতি map-এর জন্য এক সারি: সারি 1 = Map 1, সারি 2 = Map 2, সারি 3 = Map 3।
  Map 2-এর [2,31] নিশ্চিত করা goal। Map 1-এর [2,29] ও Map 3-এর [3,22] calibration-এর cell, দুটিই
  0.762 m clearance-এ ব্যবহারযোগ্য। অন্য goal চাইলে শুধু এই সংখ্যা বদলান।

true করলে কী হয়
  - Goal-only mode-এ (START = rover-এর GPS): map-এর জানালায় ROVER ও GOAL দেখানো হয়, কোনো click
    চাওয়া হয় না, planning সঙ্গে সঙ্গে শুরু হয়।
  - Legacy mode-এ (rt.simulationMode = true, অথবা rt.startFromRoverGps = false): শুধু START click
    করতে হয়, GOAL click চাওয়া হয় না।
  - Command Window-এ একটি লাইন আসে:
        GOAL MODE           : FIXED [2,31] from rt.fixedGoalRC (rt.useFixedGoal = true), no click
    false থাকলে:
        GOAL MODE           : CLICK on the map
  - Fixed goal-ও click-এর মতো একই তিনটি পরীক্ষা পার হয়: map-এর ভেতরে, free cell, এবং obstacle
    থেকে অন্তত route clearance দূরে। কোনো পরীক্ষায় না টিকলে script কারণ জানিয়ে থেমে যায়, ROS-এ
    সংযোগের আগেই। তখন কিছু plan বা upload হয় না। Script নিজে থেকে click-এ ফেরে না, goal অন্য
    cell-এ সরায়ও না।
  - "ALREADY AT GOAL" পরীক্ষা আগের মতোই থাকে।
  - সংরক্ষিত MAT ফাইলে নতুন variable initialGoalFixed (true = setting থেকে, false = click)।
    Reroute server বদলায়নি; সে আগের মতোই initialGoalRC থেকে goal নেয়।
  - rt.useFixedGoal-এ true/false (বা 1/0) ছাড়া অন্য কিছু দিলে (যেমন 'true' লেখা) script থেমে যায়।

পুরনো settings ফাইল (যেখানে এই দুই লাইন নেই) দিয়েও script চলে: তখন আগের মতো click।

ফাইল
  daga_fixed_goal_setting.m     নতুন (70 লাইন, md5 a27d429d31f0ad81421e4d5a8d6f5ed9)
  DAGA_initial_mission_ros.m    বদলেছে (740 লাইন, md5 61a9ea4364ec1c817bd1d521d2acfbf6;
                                আগে 696 লাইন, md5 9d82aa7348b6ceb11a0b84a54de0197e)
  daga_runtime_settings.m       শেষে নতুন setting-এর লাইন যোগ (ডিফল্ট false)
  DAGA_plan.m, daga_ros_reroute_server_integrated.m, daga_map_config.m বদলায়নি।

যাচাই (GNU Octave 8.4, আলাদা কপিতে; MATLAB-এ এখনো নয়)
  Click, ROS ও ছবির function-এর জায়গায় পরীক্ষার stand-in বসিয়ে পুরো script চালানো হয়েছে; planner-এর
  জায়গায় একটি recorder, যা script কোন start ও goal পাঠাল তা লিখে রাখে।
  - ডিফল্ট setting-এ পুরনো ও নতুন script-এর output লাইন ধরে মিলেছে (4টি ক্ষেত্র: goal-only,
    simulation, legacy hardware, এবং প্রত্যাখ্যাত click)। পার্থক্য শুধু নতুন "GOAL MODE" লাইন ও
    MAT ফাইলের initialGoalFixed।
  - true করলে তিনটি map-এই কোনো GOAL click চাওয়া হয়নি; planner পেয়েছে [2,29], [2,31], [3,22]।
  - ভুল মানে (clearance zone-এর [2,33], obstacle cell, map-এর বাইরে, সারি নেই, ভগ্নাংশ, 'true'
    লেখা) script ROS-এ সংযোগের আগেই থেমেছে; planner ডাকা হয়নি।
  - আসল DAGA_plan.m দিয়ে একটি পুরো run (simulation mode): Map 2, START click [40,16], fixed goal
    [2,31]। GOAL click চাওয়া হয়নি; route [40,16] [21,25] [19,28] [2,31], 41.89 m, routeSource 'ga',
    clearance OK (সবচেয়ে ছোট gap 0.927 m); MAT ফাইলে initialGoalRC = [2,31], initialGoalFixed = true।

MATLAB-এ দেখে নেওয়া (robot ছাড়া)
  1. daga_runtime_settings.m-এ সাময়িকভাবে:  rt.simulationMode = true;  rt.useFixedGoal = true;
  2. চালান:  DAGA_initial_mission_ros
  3. শুধু START click চাওয়া হবে। Command Window-এ "GOAL MODE : FIXED [...]" লাইন এবং
     "Selected goal RC" লাইনে সেই map-এর fixed goal আসবে।
  4. শেষে rt.simulationMode আগের মানে ফিরিয়ে দিন।
