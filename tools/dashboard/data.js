window.DEFAULT_DATA_VERSION = 7;

window.DEFAULT_PROGRESS_ITEMS = [
  {
    id: "p-voxel-overworld",
    title: "Full 3D Voxel Overworld + Mass-Conserving Water",
    category: "World & Biomes",
    status: "done",
    desc: "ย้าย Overworld เป็น Full 3D Voxel ล้วน (Single Source of Truth) พร้อม 13 ไบโอม, บล็อก Clay ริมน้ำ, แร่ 6 ชนิดจริงบนผนัง 3D, Slope เนียน (kSmoothTerrainBit), และน้ำฟิสิกส์มวลจริง Active-Cell Cellular Automata (lazy waterMass)",
    files: ["src/world/VoxelWaterSim.cpp", "src/world/TerrainGenerator.cpp", "src/world/Chunk.hpp", "assets/shaders/voxel.vert"]
  },
  {
    id: "p-climate-biomes",
    title: "Continental Climate & 13 Biomes",
    category: "World & Biomes",
    status: "done",
    desc: "ระบบภูมิอากาศ 2 แกน (Temperature × Moisture) สเกลทวีปใหญ่ 1,500m–3,000m พร้อม Elevation Lapse Rate, Coastal/Riparian Moisture, Foothills, Floodplain, และ 13 ไบโอม (ไม่มี Sakura). จุดเกิดเริ่มต้นล็อกไว้ในเขตอบอุ่นสร้างฐานง่าย",
    files: ["src/world/TerrainGenerator.hpp", "src/world/TerrainGenerator.cpp", "assets/shaders/terrain.frag"]
  },
  {
    id: "p-forest-groves",
    title: "Space-Colonization Trees & Coherent Groves",
    category: "World & Biomes",
    status: "done",
    desc: "ต้นไม้ไม่เกิดปนกันมั่ว ใช้ grove field (~145m) จัดกลุ่มดงไม้ชนิดเดียวกัน, canopy density (~82m) สร้างทุ่งโล่งกลางป่า, และ treeline dwarfing ใกล้ยอดเขาหิมะ",
    files: ["src/world/TreeSystem.hpp", "src/world/TreeSystem.cpp", "assets/shaders/tree.frag"]
  },
  {
    id: "p-rivers-hydrology",
    title: "Priority-Flood + D8 Flow Accumulation Rivers",
    category: "Water & Physics",
    status: "done",
    desc: "เติมแอ่งด้วย Priority-Flood (Barnes et al. 2014) + D8 Flow Accumulation ทำให้แม่น้ำไหลลงทะเลได้ 100%, ความกว้างแปรผันตาม sqrt(accum), และทำ Point-Bar / Cut-Bank asymmetry ตามโค้งน้ำ",
    files: ["src/world/RiverSystem.cpp", "src/world/HeightmapMesher.cpp", "src/world/World.cpp"]
  },
  {
    id: "p-water-solver",
    title: "Virtual-Pipe Shallow Water & Cave Water",
    category: "Water & Physics",
    status: "done",
    desc: "จำลองน้ำไหลเรียลไทม์ (Mei et al. 2007) รองรับขุดคูข้างแม่น้ำ/บ่อน้ำ/อุโมงค์ใต้ดินให้ทะลุหากันได้จริง พร้อมน้ำตกและริ้วน้ำแบบ Dual-Phase Flow Advection",
    files: ["src/world/WaterSolver.hpp", "src/world/CaveWaterSystem.cpp", "src/world/CarveVolume.cpp"]
  },
  {
    id: "p-ore-system",
    title: "Geological Ore Veins & Voronoi Outcrops",
    category: "Mining & Ores",
    status: "done",
    desc: "แร่ 6 ชนิด (Coal, Copper, Tin, Iron, Silver, Gold) เกิดตามเขตธรณีวิทยา + ไบโอม/ความสูง/ความลึก มีทั้งโขดแร่ Voronoi บนผิวดินและสายแร่ 3D เอียงใต้ภูเขาที่ขุดด้วย Pickaxe ได้จริง",
    files: ["src/world/TerrainGenerator.cpp", "src/world/MeshSlicer.cpp", "src/core/App.cpp"]
  },
  {
    id: "p-mine-layers",
    title: "Floor-Based Mine Layers & Fog-of-War",
    category: "Mining & Ores",
    status: "done",
    desc: "ลงเหมืองใต้ดินผ่าน Mine Shaft ตามพิกัด (x, z) เดียวกับ Overworld พร้อมแผนที่ Fog-of-War [M] และคบเพลิง Point Light Real-time",
    files: ["src/world/MineDualHeightmap.cpp", "src/world/World.cpp"]
  },
  {
    id: "p-direct-build",
    title: "Direct Log Pillar/Beam & Wood Plank Building",
    category: "Building & Logs",
    status: "done",
    desc: "ตัดขั้นตอน Blueprint เปล่าออก: แบกซุง 1 ท่อน + [B] วาง Pillar ตั้งและ Beam แนวนอน (พร้อมลูกศรเส้นประสีขาว 3D) ได้ทันที, กด [R] หมุนทีละ 45°, ใช้ Wood Plank วาง Wall/Door/Window/Floor/Roof",
    files: ["src/world/BuildSystem.hpp", "src/world/BuildSystem.cpp", "src/core/BuildWheelUi.cpp"]
  },
  {
    id: "p-felled-logs",
    title: "6-DOF Felled Trees, Log Carry & Snap Stacking",
    category: "Building & Logs",
    status: "done",
    desc: "ตัดต้นไม้ล้มเป็น 6-DOF ragdoll + ตอไม้ 6 เหลี่ยมโคนผาย, สับเป็น bucked log (0.375m), แบก 1 ท่อนบนบ่าพร้อมมือประคอง, คลิกขวาวาง snap ซ้อน/เรียงกองได้, สับซ้ำได้ Wood Plank",
    files: ["src/world/FelledLogSystem.cpp", "src/world/MeshSlicer.cpp", "src/gfx/Renderer.cpp"]
  },
  {
    id: "p-maps",
    title: "Infinite Top-Down [M] & Isometric Terrain [<]",
    category: "UI & Maps",
    status: "done",
    desc: "แผนที่มุมสูง [M] โหลดเลยระยะ chunk ได้เรื่อยๆ ซูมด้วย Wheel และแผนที่ Isometric Terrain [<] แบบ continuous smooth mesh แสดงทั้ง 13 ไบโอม เลื่อนด้วย WASD",
    files: ["src/world/World.cpp", "src/gfx/Renderer.cpp", "src/core/App.cpp"]
  },
  {
    id: "p-npc-houses",
    title: "Colony NPCs & Timber-Framed Houses",
    category: "NPC & Colony",
    status: "done",
    desc: "NPC โมเดลเดียวกับผู้เล่นสุ่มสกินตามอาชีพ เดิน/ตัดไม้/ฝากของลง Crate และบ้าน NPC แบบโครงไม้ Valheim (4 Pillar + 4 Beam + DoorWall + WindowWall + sloped Roof)",
    files: ["src/world/ColonySystem.cpp", "src/core/App.cpp", "src/world/AnimationSystem.cpp"]
  },
  {
    id: "p-inventory-craft",
    title: "32-Slot Grid Inventory & Terraria Craft List",
    category: "UI & Maps",
    status: "done",
    desc: "กระเป๋าช่องสี่เหลี่ยม 8×4 (32 ช่อง) และหน้าคราฟแบบ List พร้อมรายละเอียด/วัตถุดิบ ธีม monochrome โปร่งดำขอบขาวบาง",
    files: ["src/world/InventorySystem.cpp", "src/core/CraftUi.cpp"]
  },
  {
    id: "p-clay-kiln",
    title: "Voxel Clay Forming (VS-Style) & Permanent Kiln",
    category: "Survival & Tools",
    status: "done",
    desc: "ขุด Clay ริมแม่น้ำ/น้ำ, วาง Forming Plate [P], ปั้น voxel 16×16 ทีละชั้นแบบ Vintage Story (LMB/RMB/[T] 1×1–3×3/[X]) พร้อม ghost guide เฉพาะชั้นปัจจุบัน + เตือนสีแดงช่องเกิน, และเผาใน Kiln ถาวร [K]",
    files: ["src/world/ClayFormingSystem.cpp", "src/world/KilnSystem.cpp", "assets/shaders/clay.frag"]
  },
  {
    id: "p-vitals-tools",
    title: "Survival Vitals & Unturned Two-Handed Swing",
    category: "Survival & Tools",
    status: "done",
    desc: "หลอด HP / Hunger / Stamina พร้อม fall damage & exhaustion และจังหวะง้าง-ฟาดเครื่องมือสไตล์ Unturned (WindUp → Strike → Recover)",
    files: ["src/ecs/Components.hpp", "src/world/Physics.cpp", "src/core/App.cpp"]
  },
  {
    id: "p-dashboard",
    title: "Progress Hub & Tech Tree Node Editor",
    category: "Tech & Research",
    status: "done",
    desc: "เว็บรวม Progress ระบบทั้งหมด + Node Editor ลากต่อเส้นออกแบบ Tech Tree พร้อม Era lanes สไตล์ Civ, ไฮไลต์เส้นทาง prerequisite, ค้นหา, และ Export/Import JSON",
    files: ["tools/dashboard/index.html", "tools/dashboard/app.js", "tools/dashboard/data.js"]
  },
  {
    id: "p-tech-design",
    title: "Dr. Stone × Civ Tech Tree Design (72 nodes)",
    category: "Tech & Research",
    status: "wip",
    desc: "ร่างสาย Tech 6 ยุค: Stone → Fire & Wood → Bronze & Chemistry → Gears & Iron → Steel & Industry → Electricity & Science พร้อมสายสัตว์/ล่า/ฟอกหนัง/ปศุสัตว์ ปลายทางคือวิทยุแบบ Senku",
    files: ["tools/dashboard/data.js"]
  },
  {
    id: "p-chemistry",
    title: "Chemistry Station & Recipe Graph",
    category: "Tech & Research",
    status: "plan",
    desc: "Kiln / Furnace / Lab / Still เป็น Station + Recipe Chain (Charcoal, Quicklime, Soap, Glass, Alcohol, H₂SO₄, HNO₃, Black Powder) ไม่จำลองโมเลกุลจริง แต่ต้องเดินทางข้ามไบโอมหาวัตถุดิบ",
    files: ["src/world/ChemistrySystem.hpp (new)", "src/core/CraftUi.cpp"]
  },
  {
    id: "p-kinetic",
    title: "Kinetic Gear Network (RPM / Torque Solver)",
    category: "Tech & Research",
    status: "plan",
    desc: "Graph solver แบบ BFS (คล้าย computeBuildStability) — Source: Waterwheel/Windmill/Steam → Shaft/Gear/Gearbox → Consumer: Sawmill/Millstone/Bellows/Trip Hammer/Pump",
    files: ["src/world/KineticNetwork.hpp (new)", "src/world/WaterwheelSystem.cpp"]
  },
  {
    id: "p-electricity",
    title: "Electricity Network (Battery / Dynamo → Wire → Consumers)",
    category: "Tech & Research",
    status: "plan",
    desc: "Voltaic Battery และ Dynamo (หมุนจาก Kinetic Network) จ่ายไฟผ่าน Copper Wire ไปยัง Arc Lamp, Telegraph, Electrolysis, Vacuum Tube และ Radio",
    files: ["src/world/PowerGrid.hpp (new)"]
  },
  {
    id: "p-smelting",
    title: "Furnace / Charcoal Kiln & Metal Smelting",
    category: "Mining & Ores",
    status: "plan",
    desc: "เผา Wood เป็น Charcoal, หลอม Copper + Tin → Bronze Ingot, หลอม Iron / Silver / Gold เพื่อใช้คราฟเครื่องมือและอาวุธระดับสูง",
    files: ["src/core/CraftUi.cpp", "src/world/InventorySystem.hpp"]
  },
  {
    id: "p-tool-tiers",
    title: "Tool Progression Tiers (Bronze / Iron / Steel)",
    category: "Survival & Tools",
    status: "plan",
    desc: "อัปเกรด Pickaxe / Axe ตามระดับแร่ เพื่อให้ขุดหินแข็ง/สายแร่ระดับสูงเร็วขึ้นและปลดล็อกการขุดแร่ Tier ถัดไป",
    files: ["src/world/ToolSystem.hpp", "src/core/App.cpp"]
  },
  {
    id: "p-deep-mine",
    title: "Deep Mine Floors F2 / F3 Progression",
    category: "Mining & Ores",
    status: "wip",
    desc: "ต่อยอดระบบ Mine Layer ให้มีบันได/ปล่องลงชั้นลึกขึ้นพร้อมแร่หายากและศัตรูประจำชั้น",
    files: ["src/world/MineDualHeightmap.cpp"]
  }
];

(() => {
  const COL_W = 390;
  const ROW_H = 228;
  const colX = col => 90 + col * COL_W;
  const rowY = row => 96 + row * ROW_H;
  const COL_TIER = [0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 5];

  // N(id, col, row, category, status, title, desc, cost, requires[])
  const N = (id, col, row, category, status, title, desc, cost, req = []) => ({
    id,
    x: colX(col),
    y: rowY(row),
    tier: `T${COL_TIER[col] ?? 5}`,
    category,
    status,
    title,
    desc,
    cost,
    req
  });

  const list = [
    // ===== Stone Age =====
    N("n-gather", 0, 1, "wood", "done", "Primitive Gathering", "เก็บ Stick, Stone, Flint ตามพื้นและชายหาด", "มือเปล่า [F]"),
    N("n-fire", 0, 3, "wood", "plan", "Fire Making", "ตีหินเหล็กไฟ/สีไม้ จุดกองไฟ ทำอาหาร ไล่ความหนาว", "Stick + Flint"),
    N("n-forage", 0, 5, "agri", "wip", "Foraging", "เก็บผลไม้ เบอร์รี่ สมุนไพร ประทังความหิว", "มือเปล่า"),

    N("n-basic-tools", 1, 0, "wood", "done", "Stone Tools", "Axe, Pickaxe, Shovel จาก Flint + Stick", "Stick + Flint + Stone", ["n-gather"]),
    N("n-logs", 1, 2, "build", "done", "Log Framing", "ตัดต้นไม้ แบกซุง วาง Pillar / Beam หมุน 45°", "Stone Axe", ["n-gather"]),
    N("n-pottery", 1, 4, "wood", "done", "Clay Pottery", "ขุดดินเหนียวริมแม่น้ำ ปั้นผิวโค้งมน 3D Surface Nets บน Plate [P]", "Clay + Forming Plate", ["n-fire"]),
    N("n-cordage", 1, 6, "wood", "plan", "Rope & Cordage", "ฟั่นเส้นใยพืชเป็นเชือก ใช้กับรอก ใบเรือ ธนู", "Plant Fiber ×6", ["n-forage"]),
    N("n-hunting", 1, 7, "agri", "plan", "Hunting & Trapping", "ล่ากวาง/หมูป่า/ไก่ตามไบโอม ได้ Meat, Hide, Fat, Bone", "Spear / Bow / Trap", ["n-basic-tools"]),

    // ===== Fire & Wood =====
    N("n-coal", 2, 0, "ore", "done", "Coal & Torch", "ขุดถ่านหินในป่า/บึง ทำคบเพลิงลงถ้ำ", "Pickaxe", ["n-basic-tools"]),
    N("n-copper-tin", 2, 1, "ore", "done", "Copper & Tin Ores", "ทองแดงตามป่าเขา + ดีบุกตะกอนริมหาด/ลำธาร", "Pickaxe (Outcrop + Vein)", ["n-basic-tools"]),
    N("n-planks", 2, 2, "build", "done", "Wood Planks", "สับซุงซ้ำได้แผ่นไม้ สร้าง Wall / Door / Window / Roof", "Bucked Log + Axe", ["n-logs"]),
    N("n-kiln", 2, 3, "chem", "done", "Charcoal Kiln", "เตาเผา Kiln ถาวร [K] ใส่เชื้อเพลิงเผาของดิบเป็น Terracotta", "Stone ×12 + Clay ×4", ["n-fire", "n-pottery"]),
    N("n-farming", 2, 4, "agri", "done", "Agriculture", "พรวนดิน Grid 1×1m [3]+[T] ปลูกพืช ตรวจความชื้นน้ำจริง 3D", "Shovel + Water", ["n-forage", "n-basic-tools"]),
    N("n-soil-chem", 3, 8, "agri", "done", "Soil Chemistry (NPK / pH)", "ดินเก็บค่า N/P/K/pH (4 bytes/แปลง) เริ่มต่างกันตามไบโอม และลดธาตุเมื่อเก็บเกี่ยว", "Farmland + Soil Test", ["n-farming"]),
    N("n-fertilizer", 4, 8, "chem", "plan", "Fertilizer & pH Control", "Manure(+N), Bone Meal(+P), Wood Ash(+K), Quicklime(+pH), Sulfur(-pH) ปรับปรุงดิน", "Ash / Bone / Lime / Sulfur", ["n-soil-chem", "n-hunting", "n-kiln"]),
    N("n-lever", 2, 5, "mech", "plan", "Lever & Pulley", "เครื่องกลอย่างง่าย ยกของหนัก ผ่อนแรงแบกซุง", "Rope + Logs", ["n-cordage", "n-logs"]),
    N("n-salt", 2, 6, "chem", "plan", "Sea Salt", "ตากน้ำทะเลในบ่อดินริมหาด ได้เกลือ (NaCl)", "Clay Pans + Seawater", ["n-pottery"]),
    N("n-tanning", 2, 7, "agri", "plan", "Leather & Tanning", "ฟอกหนังสัตว์ด้วยเปลือกไม้/ขี้เถ้า ได้ Leather ทำสูบลม สายพาน ชุด", "Raw Hide + Bark / Ash", ["n-hunting"]),
    N("n-cooking", 2, 8, "agri", "plan", "Cooking Pot & Meals", "ต้มเนื้อ/ผักในหม้อดินเผา + ไขมันสัตว์ เติม Hunger & Stamina", "Fired Pot + Meat + Fire", ["n-hunting", "n-pottery"]),

    N("n-cabin", 3, 1, "build", "done", "Timber Shelter", "บ้านโครงไม้ + Crate เก็บของ + ที่พัก NPC", "Pillars + Beams + Planks", ["n-planks"]),
    N("n-waterwheel", 3, 2, "mech", "plan", "Waterwheel", "กังหันน้ำรับกระแสน้ำจริง = แหล่ง RPM แรกของหมู่บ้าน (พักไว้ทำทีหลัง)", "Planks + River", ["n-planks"]),
    N("n-lime", 3, 3, "chem", "plan", "Quicklime", "เผาหินปูน/เปลือกหอยในเตา ได้ปูนขาว (CaO)", "Limestone + Kiln", ["n-kiln"]),
    N("n-soap", 3, 4, "chem", "plan", "Lye & Soap", "ขี้เถ้าพืช → น้ำด่าง + ไขมันสัตว์ = สบู่ฆ่าเชื้อ", "Ash + Animal Fat + Water", ["n-kiln", "n-hunting"]),
    N("n-ferment", 3, 5, "chem", "plan", "Fermentation", "หมักผลไม้/ธัญพืชในไห เป็นไวน์ ตั้งต้นแอลกอฮอล์", "Fruit + Clay Jar", ["n-farming", "n-pottery"]),
    N("n-saltpeter", 3, 6, "chem", "plan", "Saltpeter (KNO₃)", "สกัดไนเตรตจากมูลสัตว์/กองปุ๋ยหมักในคอกหรือถ้ำ", "Manure + Compost + Water", ["n-farming", "n-husbandry"]),
    N("n-husbandry", 3, 7, "agri", "plan", "Animal Husbandry", "เลี้ยงสัตว์ในคอก เก็บ Egg, Milk, Wool, Manure ต่อเนื่อง", "Fence + Feed + Wild Animals", ["n-hunting", "n-farming"]),

    // ===== Bronze & Chemistry =====
    N("n-bronze", 4, 0, "ore", "plan", "Bronze Smelting", "ทองแดง + ดีบุก + ถ่าน หลอมเป็นสำริด", "2 Copper + 1 Tin + Charcoal", ["n-coal", "n-copper-tin", "n-kiln"]),
    N("n-glass", 4, 2, "chem", "plan", "Glassmaking", "ทราย + ปูนขาว + โซดาแอช หลอมเป็นแก้วใส", "Sand + Lime + Soda Ash", ["n-lime", "n-soap"]),
    N("n-masonry", 4, 3, "build", "plan", "Stone Masonry", "ปูนก่อ + หินตัด ปลดล็อกวัสดุก่อสร้าง Stone", "Stone + Mortar", ["n-lime"]),
    N("n-gears", 4, 4, "mech", "plan", "Wooden Gears & Shafts", "เฟือง/เพลาไม้ ส่ง RPM จากกังหันน้ำไปเครื่องจักร", "Planks + Pegs", ["n-waterwheel", "n-lever"]),
    N("n-remedy", 4, 5, "sci", "plan", "Herbal Remedy", "ต้มสมุนไพร + สบู่ล้างแผล รักษาบาดแผลเบื้องต้น", "Herbs + Soap", ["n-soap"]),
    N("n-raft", 4, 6, "build", "plan", "Raft & Sail", "แพไม้ + ใบเรือ ข้ามแม่น้ำ/ทะเลไปไบโอมอื่น", "Logs + Rope", ["n-cordage", "n-planks"]),
    N("n-cart", 4, 7, "mech", "plan", "Pack Animals & Cart", "ฝึกสัตว์ลากเกวียน ขนซุง/แร่ข้ามไบโอมสเกลทวีปใหญ่", "Animal + Gears + Planks", ["n-husbandry", "n-gears"]),

    N("n-bronze-tools", 5, 0, "ore", "plan", "Bronze Tools", "Pickaxe/Axe สำริด ขุดเร็วขึ้น ขุดแร่เหล็กได้", "Bronze Ingot ×3", ["n-bronze"]),
    N("n-lab", 5, 1, "chem", "plan", "Chemistry Lab", "ขวดแก้ว รีทอร์ต หลอดทดลอง — ห้องแล็บของ Senku", "Glassware + Table", ["n-glass"]),
    N("n-distill", 5, 2, "chem", "plan", "Distillation", "กลั่นแอลกอฮอล์บริสุทธิ์ น้ำมันหอม น้ำสะอาด", "Glass Still + Wine", ["n-glass", "n-ferment"]),
    N("n-sawmill", 5, 3, "mech", "plan", "Sawmill", "เลื่อยพลังน้ำ แปรรูปซุง → แผ่นไม้อัตโนมัติ", "Gears + Bronze Saw", ["n-gears", "n-bronze"]),
    N("n-millstone", 5, 4, "mech", "plan", "Millstone", "โม่หินหมุนด้วยเฟือง บดข้าว → แป้ง", "Gears + Stone", ["n-gears", "n-farming"]),
    N("n-bellows", 5, 5, "mech", "plan", "Bellows", "สูบลมด้วยเพลาเฟือง เร่งไฟเตาให้ร้อนพอหลอมเหล็ก", "Gears + Leather", ["n-gears", "n-tanning"]),
    N("n-windmill", 5, 6, "mech", "plan", "Windmill", "แหล่ง RPM จากลมบนที่สูง ไม่ต้องพึ่งแม่น้ำ", "Gears + Sail Cloth", ["n-gears", "n-cordage"]),
    N("n-sulfur", 5, 7, "chem", "plan", "Sulfur", "เก็บกำมะถันจากบ่อน้ำพุร้อน / ถ้ำภูเขาไฟ", "Bronze Pickaxe", ["n-bronze"]),

    // ===== Gears & Iron =====
    N("n-iron", 6, 0, "iron", "plan", "Iron Bloomery", "Bog Iron จากบึง + สายแร่เหล็กภูเขา หลอมในเตาบลูม", "Iron Ore + Charcoal + Bellows", ["n-bronze-tools", "n-bellows"]),
    N("n-antiseptic", 6, 1, "sci", "plan", "Antiseptics", "แอลกอฮอล์ฆ่าเชื้อ + สบู่ ลดการติดเชื้อของชาวบ้าน", "Alcohol + Soap", ["n-distill", "n-remedy"]),
    N("n-sulfuric", 6, 2, "chem", "plan", "Sulfuric Acid", "เผากำมะถันแล้วดูดซับน้ำ ได้ H₂SO₄ — ราชาแห่งเคมี", "Sulfur + Lab", ["n-sulfur", "n-lab"]),
    N("n-powder", 6, 3, "chem", "plan", "Black Powder", "ดินประสิว + กำมะถัน + ถ่าน = ดินปืน", "75% KNO₃ / 15% C / 10% S", ["n-sulfur", "n-saltpeter", "n-kiln"]),
    N("n-gearbox", 6, 4, "mech", "plan", "Gearbox & Belts", "เปลี่ยนอัตราทด/แกนหมุน แบ่งพลังงานให้หลายเครื่อง", "Gears + Leather Belt", ["n-sawmill", "n-millstone", "n-tanning"]),
    N("n-paper", 6, 5, "sci", "plan", "Paper", "เยื่อไม้ + น้ำด่าง → กระดาษ บันทึกพิมพ์เขียว", "Wood Pulp + Lye", ["n-sawmill", "n-soap"]),
    N("n-lenses", 6, 6, "sci", "plan", "Lenses", "ขัดแก้วเป็นเลนส์ แว่นขยาย จุดไฟด้วยแสงแดด", "Glass + Polish", ["n-lab"]),

    N("n-iron-tools", 7, 0, "iron", "plan", "Iron Tools", "เครื่องมือเหล็ก ขุดเงิน/ทอง ลงเหมืองชั้นลึก", "Iron Ingot ×3", ["n-iron"]),
    N("n-compass", 7, 1, "sci", "plan", "Magnetite Compass", "หินแม่เหล็ก + เข็มเหล็กลอยน้ำ ชี้ทิศข้ามทวีป", "Magnetite + Iron Needle", ["n-iron"]),
    N("n-nitric", 7, 2, "chem", "plan", "Nitric Acid", "ดินประสิว + กรดซัลฟิวริก กลั่นได้ HNO₃", "KNO₃ + H₂SO₄", ["n-sulfuric", "n-saltpeter"]),
    N("n-blast", 7, 3, "chem", "plan", "Blast Mining", "ระเบิดดินปืนเจาะหินก้อนใหญ่ผ่าน CarveVolume", "Black Powder Charge", ["n-powder", "n-iron"]),
    N("n-hammer", 7, 4, "mech", "plan", "Trip Hammer & Forge", "ค้อนพลังน้ำตีเหล็กเป็นแผ่น/แท่งอัตโนมัติ", "Gearbox + Iron Head", ["n-gearbox", "n-iron"]),
    N("n-telescope", 7, 5, "sci", "plan", "Telescope", "มองไกล ขยายระยะแผนที่ [M] / [<]", "2 Lenses + Bronze Tube", ["n-lenses", "n-paper"]),
    N("n-pump", 7, 6, "mech", "plan", "Archimedes Pump", "สกรูเฟืองดึงน้ำผ่าน WaterSolver ทดน้ำเข้าไร่", "Gearbox + Planks", ["n-gearbox"]),

    // ===== Steel & Industry =====
    N("n-silver", 8, 0, "rare", "plan", "Silver", "สายแร่ไฮโดรเทอร์มอลบนยอดเขา Alpine / Tundra", "Iron Pickaxe", ["n-iron-tools"]),
    N("n-gold", 8, 1, "rare", "plan", "Gold", "สายควอตซ์ทองคำในหน้าผา Desert / Savanna", "Iron Pickaxe", ["n-iron-tools"]),
    N("n-steel", 8, 2, "iron", "plan", "Steel", "คุมคาร์บอนในเบ้าหลอม ได้เหล็กกล้าแข็งแรง", "Iron + Charcoal + Crucible", ["n-hammer", "n-iron-tools"]),
    N("n-concrete", 8, 3, "build", "plan", "Concrete", "บดปูน + กรวด + น้ำ ได้วัสดุก่อสร้างแข็งแรงที่สุด", "Lime + Gravel + Water", ["n-masonry", "n-hammer"]),
    N("n-wire", 8, 4, "elec", "plan", "Copper Wire", "ดึงทองแดงผ่านแม่พิมพ์เป็นเส้นลวด", "Copper + Drawplate", ["n-hammer", "n-bronze-tools"]),
    N("n-nitro", 8, 5, "chem", "plan", "Nitroglycerin", "กรดไนตริก + กลีเซอรีนจากการทำสบู่ — ระเบิดแรงสูง", "HNO₃ + Glycerin", ["n-nitric", "n-soap"]),
    N("n-press", 8, 6, "sci", "plan", "Printing Press", "พิมพ์ตำรา เร่งความเร็วการวิจัยทั้งหมู่บ้าน", "Paper + Iron Type", ["n-paper", "n-hammer"]),

    N("n-deepmine", 9, 0, "iron", "wip", "Deep Mine F2 / F3", "ปล่องลงเหมืองชั้นลึก แร่หายาก + ศัตรูประจำชั้น", "Steel Pickaxe + Black Powder", ["n-steel", "n-blast"]),
    N("n-battery", 9, 1, "elec", "plan", "Voltaic Battery", "แผ่นทองแดง/เหล็ก + กรด = ไฟฟ้าก้อนแรกแบบ Senku", "Copper + Iron + Acid", ["n-wire", "n-sulfuric"]),
    N("n-steam", 9, 2, "mech", "plan", "Steam Engine", "หม้อต้ม + ลูกสูบ แหล่ง RPM แรงสูงไม่ง้อแม่น้ำ", "Steel + Boiler", ["n-steel", "n-pump"]),
    N("n-magnet", 9, 3, "elec", "plan", "Electromagnet", "พันขดลวดทองแดงรอบแกนเหล็ก สร้างสนามแม่เหล็ก", "Copper Wire + Iron Core", ["n-wire", "n-compass"]),
    N("n-sulfa", 9, 4, "sci", "plan", "Sulfa Drug", "ยาปฏิชีวนะซัลฟา รักษาโรคร้ายแรง (Dr. Stone!)", "H₂SO₄ + Lab", ["n-sulfuric", "n-antiseptic"]),
    N("n-rails", 9, 5, "mech", "plan", "Minecart Rails", "รางเหล็ก + รถเข็นแร่ ขนของจากเหมืองลึก", "Steel Rails + Planks", ["n-steel"]),

    // ===== Electricity & Science =====
    N("n-dynamo", 10, 1, "elec", "plan", "Dynamo", "หมุนขดลวดในสนามแม่เหล็กด้วยกังหัน/ไอน้ำ ผลิตไฟฟ้า", "Electromagnet + RPM", ["n-magnet", "n-steam"]),
    N("n-telegraph", 10, 2, "elec", "plan", "Telegraph", "ส่งรหัสมอร์สผ่านสายไฟไปหมู่บ้านอื่น", "Battery + Wire", ["n-battery", "n-magnet"]),
    N("n-lamp", 10, 3, "elec", "plan", "Arc Lamp", "หลอดไฟอาร์ก ส่องสว่างหมู่บ้าน/เหมืองตอนกลางคืน", "Battery + Carbon Rods", ["n-battery"]),
    N("n-electrolysis", 10, 4, "chem", "plan", "Electrolysis", "แยกน้ำเกลือได้คลอรีน/โซดาไฟ และโลหะบริสุทธิ์", "Battery + Brine", ["n-battery", "n-salt"]),

    N("n-vacuum", 11, 2, "elec", "plan", "Vacuum Tube", "หลอดสุญญากาศ ขยายสัญญาณไฟฟ้า", "Glass + Pump + Wire", ["n-dynamo", "n-pump", "n-glass"]),
    N("n-radio", 12, 2, "elec", "plan", "Radio", "วิทยุสื่อสาร — เป้าหมายใหญ่ของอาณาจักรวิทยาศาสตร์!", "Vacuum Tube + Antenna", ["n-vacuum", "n-telegraph"])
  ];

  const nodes = list.map(({ req, ...rest }) => rest);
  const edges = [];
  list.forEach(node => {
    node.req.forEach(from => {
      edges.push({ id: `e-${from}-${node.id}`, from, to: node.id });
    });
  });

  const bandH = rowY(9) + 90;
  window.DEFAULT_TECH_TREE = {
    eras: [
      { name: "Stone Age", tier: "T0", x: 30, w: COL_W * 2, h: bandH },
      { name: "Fire & Wood", tier: "T1", x: 30 + COL_W * 2, w: COL_W * 2, h: bandH },
      { name: "Bronze & Chemistry", tier: "T2", x: 30 + COL_W * 4, w: COL_W * 2, h: bandH },
      { name: "Gears & Iron", tier: "T3", x: 30 + COL_W * 6, w: COL_W * 2, h: bandH },
      { name: "Steel & Industry", tier: "T4", x: 30 + COL_W * 8, w: COL_W * 2, h: bandH },
      { name: "Electricity & Science", tier: "T5", x: 30 + COL_W * 10, w: COL_W * 3 + 40, h: bandH }
    ],
    nodes,
    edges
  };
})();
