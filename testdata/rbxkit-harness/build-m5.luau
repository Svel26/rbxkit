--!nonstrict
-- build-m5.luau — idempotent builder for the rbxkit M5 navigation fixtures.
--
-- Run in Roblox Studio (Edit mode), e.g. via the Studio MCP `execute_luau`
-- tool with datamodel_type "Edit". Safe to re-run: destroys and rebuilds
-- Workspace.NavFixtures, clears/rebuilds the dedicated Terrain region, and
-- recreates ServerScriptService.RbxKitNavHarness.
--
-- After building: save and publish the place in Studio so the Roblox player
-- app can load the updated geometry for rbxkit testing.

local ws = workspace
local sss = game:GetService("ServerScriptService")
local PhysicsService = game:GetService("PhysicsService")
local terrain = ws.Terrain

local oldNav = ws:FindFirstChild("NavFixtures")
if oldNav then oldNav:Destroy() end
local oldNavScript = sss:FindFirstChild("RbxKitNavHarness")
if oldNavScript then oldNavScript:Destroy() end

terrain:FillBlock(CFrame.new(-40, 12, -55), Vector3.new(90, 36, 90), Enum.Material.Air)

local function addLabel(part, text, color)
	local bb = Instance.new("BillboardGui")
	bb.Name = "Label"
	bb.Size = UDim2.new(10, 0, 2.5, 0)
	bb.StudsOffset = Vector3.new(0, part.Size.Y * 0.5 + 2.2, 0)
	bb.AlwaysOnTop = false
	bb.MaxDistance = 100
	local tl = Instance.new("TextLabel")
	tl.Size = UDim2.new(1, 0, 1, 0)
	tl.BackgroundColor3 = Color3.fromRGB(20, 20, 24)
	tl.BackgroundTransparency = 0.25
	tl.BorderSizePixel = 0
	tl.TextColor3 = color or Color3.fromRGB(255, 255, 255)
	tl.TextScaled = true
	tl.Font = Enum.Font.GothamBold
	tl.Text = text
	tl.Parent = bb
	bb.Parent = part
end

local nav = Instance.new("Folder")
nav.Name = "NavFixtures"
nav.Parent = ws

local info = Instance.new("StringValue")
info.Name = "NavInfo"
info.Value = "rbxkit M5 fixtures: Terrain (solid+water), CSG UnionOperation arches (Box/Hull/Precise), CollisionGroups, TrussPart ladder, MovingPlatform/Obstacle"
info.Parent = nav

-- 1. Smooth Terrain (solid grassy plateau, rock hill, sand ramp, water pool).
local terrainFolder = Instance.new("Folder")
terrainFolder.Name = "TerrainMarkers"
terrainFolder.Parent = nav

terrain:FillBlock(CFrame.new(-42, 5, -55), Vector3.new(52, 10, 50), Enum.Material.Grass)
terrain:FillWedge(
	CFrame.new(-42, 5, -21) * CFrame.Angles(0, math.pi, 0),
	Vector3.new(16, 10, 18),
	Enum.Material.Sand
)
terrain:FillBall(Vector3.new(-60, 10, -64), 10, Enum.Material.Rock)
terrain:FillBlock(CFrame.new(-34, 6, -56), Vector3.new(22, 10, 22), Enum.Material.Air)
terrain:FillBlock(CFrame.new(-34, 5, -56), Vector3.new(22, 8, 22), Enum.Material.Water)
terrain:FillWedge(
	CFrame.new(-34, 4, -47),
	Vector3.new(10, 6, 8),
	Enum.Material.Sand
)

local function marker(name, pos, text, col)
	local p = Instance.new("Part")
	p.Name = name
	p.Size = Vector3.new(1, 1, 1)
	p.Position = pos
	p.Anchored = true
	p.CanCollide = false
	p.Transparency = 0.5
	p.Color = col
	p.Material = Enum.Material.Neon
	p.Parent = terrainFolder
	addLabel(p, text, col)
end
marker("TerrainHillCenter", Vector3.new(-60, 21, -64), "Terrain Rock Hill\nR=10 @ (-60,10,-64)", Color3.fromRGB(220, 220, 220))
marker("TerrainWaterCenter", Vector3.new(-34, 10, -56), "Terrain Water Pool\n22x8x22 @ (-34,5,-56)", Color3.fromRGB(90, 200, 255))
marker("TerrainRampBase", Vector3.new(-42, 2, -13), "Terrain Ramp -> Plateau", Color3.fromRGB(255, 225, 130))

-- 2. CSG UnionOperation Arches (Box / Hull / PreciseConvexDecomposition).
local csgFolder = Instance.new("Folder")
csgFolder.Name = "CSGFixtures"
csgFolder.Parent = nav

local archSpecs = {
	{ name = "Arch_Box", x = 28, fidelity = Enum.CollisionFidelity.Box, color = Color3.fromRGB(220, 80, 80), label = "CSG Arch\nFidelity: Box\n(blocks tunnel)" },
	{ name = "Arch_Hull", x = 48, fidelity = Enum.CollisionFidelity.Hull, color = Color3.fromRGB(230, 170, 50), label = "CSG Arch\nFidelity: Hull\n(blocks tunnel)" },
	{ name = "Arch_Precise", x = 68, fidelity = Enum.CollisionFidelity.PreciseConvexDecomposition, color = Color3.fromRGB(70, 210, 110), label = "CSG Arch\nFidelity: Precise\n(walkable tunnel)" },
}

for _, spec in archSpecs do
	local outer = Instance.new("Part")
	outer.Size = Vector3.new(14, 12, 4)
	outer.CFrame = CFrame.new(spec.x, 6, -65)
	outer.Anchored = true
	outer.Parent = csgFolder

	local cutout = Instance.new("Part")
	cutout.Size = Vector3.new(8, 8, 6)
	cutout.CFrame = CFrame.new(spec.x, 4, -65)
	cutout.Anchored = true
	cutout.Parent = csgFolder

	local ok, result = pcall(function()
		return outer:SubtractAsync({ cutout }, spec.fidelity, Enum.RenderFidelity.Automatic)
	end)
	if ok and result then
		result.Name = spec.name
		result.Anchored = true
		result.CanCollide = true
		result.Color = spec.color
		result.Material = Enum.Material.SmoothPlastic
		result.CollisionFidelity = spec.fidelity
		result.Parent = csgFolder
		addLabel(result, spec.label, spec.color)
	end
	outer:Destroy()
	cutout:Destroy()
end

-- 3. CollisionGroups (PhysicsService).
local cgFolder = Instance.new("Folder")
cgFolder.Name = "CollisionGroups"
cgFolder.Parent = nav

local function ensureGroup(name)
	for _, g in PhysicsService:GetRegisteredCollisionGroups() do
		if g.name == name then return end
	end
	PhysicsService:RegisterCollisionGroup(name)
end

ensureGroup("RbxKitPassable")
ensureGroup("RbxKitSolid")
ensureGroup("RbxKitSelfOnly")

PhysicsService:CollisionGroupSetCollidable("RbxKitPassable", "Default", false)
PhysicsService:CollisionGroupSetCollidable("RbxKitSolid", "Default", true)
PhysicsService:CollisionGroupSetCollidable("RbxKitSelfOnly", "Default", false)
PhysicsService:CollisionGroupSetCollidable("RbxKitSelfOnly", "RbxKitSelfOnly", true)

local cgSpecs = {
	{ name = "PassableWall", x = -10, group = "RbxKitPassable", color = Color3.fromRGB(60, 230, 120), trans = 0.45, label = "CollisionGroup:\nRbxKitPassable\n(CanCollide=true, passable)" },
	{ name = "SolidGroupWall", x = 4, group = "RbxKitSolid", color = Color3.fromRGB(235, 70, 70), trans = 0.0, label = "CollisionGroup:\nRbxKitSolid\n(CanCollide=true, blocks)" },
	{ name = "SelfOnlyWall", x = 18, group = "RbxKitSelfOnly", color = Color3.fromRGB(70, 200, 240), trans = 0.4, label = "CollisionGroup:\nRbxKitSelfOnly\n(passable to Default)" },
}

for _, spec in cgSpecs do
	local wall = Instance.new("Part")
	wall.Name = spec.name
	wall.Size = Vector3.new(10, 10, 1.5)
	wall.CFrame = CFrame.new(spec.x, 5, 40)
	wall.Anchored = true
	wall.CanCollide = true
	wall.Color = spec.color
	wall.Transparency = spec.trans
	wall.Material = (spec.trans == 0) and Enum.Material.Brick or Enum.Material.ForceField
	wall.CollisionGroup = spec.group
	wall.Parent = cgFolder
	addLabel(wall, spec.label, spec.color)
end

-- 4. Climbing (TrussPart) & Dynamic Obstacles.
local climbFolder = Instance.new("Folder")
climbFolder.Name = "ClimbingAndDynamic"
climbFolder.Parent = nav

local upper = Instance.new("Part")
upper.Name = "UpperPlatform"
upper.Size = Vector3.new(14, 2, 14)
upper.CFrame = CFrame.new(46, 15, 42)
upper.Anchored = true
upper.Color = Color3.fromRGB(130, 130, 145)
upper.Material = Enum.Material.Concrete
upper.Parent = climbFolder
addLabel(upper, "UpperPlatform (Y=16)\nclimb TrussLadder", Color3.fromRGB(220, 220, 240))

local truss = Instance.new("TrussPart")
truss.Name = "TrussLadder"
truss.Size = Vector3.new(2, 16, 2)
truss.CFrame = CFrame.new(46, 8, 34)
truss.Anchored = true
truss.Color = Color3.fromRGB(240, 200, 60)
truss.Material = Enum.Material.DiamondPlate
truss.Parent = climbFolder

local startLedge = Instance.new("Part")
startLedge.Name = "StartLedge"
startLedge.Size = Vector3.new(8, 1, 10)
startLedge.CFrame = CFrame.new(60, 4.5, 42)
startLedge.Anchored = true
startLedge.Color = Color3.fromRGB(110, 110, 120)
startLedge.Material = Enum.Material.Concrete
startLedge.Parent = climbFolder

local ramp = Instance.new("WedgePart")
ramp.Name = "StartLedgeRamp"
ramp.Size = Vector3.new(8, 5, 10)
ramp.CFrame = CFrame.new(60, 2.5, 32)
ramp.Anchored = true
ramp.Color = Color3.fromRGB(150, 150, 165)
ramp.Material = Enum.Material.Concrete
ramp.Parent = climbFolder

local endLedge = Instance.new("Part")
endLedge.Name = "EndLedge"
endLedge.Size = Vector3.new(8, 1, 10)
endLedge.CFrame = CFrame.new(88, 4.5, 42)
endLedge.Anchored = true
endLedge.Color = Color3.fromRGB(110, 110, 120)
endLedge.Material = Enum.Material.Concrete
endLedge.Parent = climbFolder

local movingPlat = Instance.new("Part")
movingPlat.Name = "MovingPlatform"
movingPlat.Size = Vector3.new(8, 1, 10)
movingPlat.CFrame = CFrame.new(74, 4.5, 42)
movingPlat.Anchored = true
movingPlat.Color = Color3.fromRGB(255, 140, 40)
movingPlat.Material = Enum.Material.SmoothPlastic
movingPlat.Parent = climbFolder
addLabel(movingPlat, "MovingPlatform\nX: 68..80", Color3.fromRGB(255, 180, 90))

local movingObs = Instance.new("Part")
movingObs.Name = "MovingObstacle"
movingObs.Size = Vector3.new(4, 6, 4)
movingObs.CFrame = CFrame.new(74, 3, 22)
movingObs.Anchored = true
movingObs.Color = Color3.fromRGB(255, 65, 130)
movingObs.Material = Enum.Material.Neon
movingObs.Parent = climbFolder
addLabel(movingObs, "MovingObstacle\nX: 62..86", Color3.fromRGB(255, 130, 180))

-- Create RbxKitNavHarness in ServerScriptService (paste RbxKitNavHarness.server.lua source).
local navScript = Instance.new("Script")
navScript.Name = "RbxKitNavHarness"
navScript.Parent = sss

return "M5 fixtures built"
