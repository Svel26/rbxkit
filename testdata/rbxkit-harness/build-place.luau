--!nonstrict
-- build-place.luau — idempotent builder for the rbxkit harness place.
--
-- Run in Roblox Studio (Edit mode), e.g. via the Studio MCP `execute_luau`
-- tool with datamodel_type "Edit", or paste into the Studio command bar.
-- Safe to re-run: destroys and rebuilds Fixtures/Baseplate/HarnessSpawn
-- and recreates the RbxKitHarness script from RbxKitHarness.server.lua.
--
-- After building: File > Save to Roblox, File > Publish to Roblox, then
-- open the published place in the Roblox player app so rbxkit can attach
-- (Studio's own Play mode runs the game in-process, which `rbx attach`
-- does not see; see README.md).

local ws = workspace
local sss = game:GetService("ServerScriptService")
local lighting = game:GetService("Lighting")

-- Idempotent rebuild: remove previous harness artifacts.
for _, name in { "Fixtures", "Baseplate", "HarnessSpawn" } do
	local old = ws:FindFirstChild(name)
	if old then old:Destroy() end
end
local oldHarness = sss:FindFirstChild("RbxKitHarness")
if oldHarness then oldHarness:Destroy() end

-- Ground: baseplate + spawn.
local baseplate = Instance.new("Part")
baseplate.Name = "Baseplate"
baseplate.Size = Vector3.new(512, 20, 512)
baseplate.Position = Vector3.new(0, -10, 0)
baseplate.Anchored = true
baseplate.Material = Enum.Material.Slate
baseplate.Color = Color3.fromRGB(90, 90, 90)
baseplate.Parent = ws

local spawn = Instance.new("SpawnLocation")
spawn.Name = "HarnessSpawn"
spawn.Size = Vector3.new(12, 1, 12)
spawn.Position = Vector3.new(0, 0.5, 0)
spawn.Anchored = true
spawn.Duration = 0
spawn.Neutral = true
spawn.Parent = ws

-- Fixtures container.
local fixtures = Instance.new("Folder")
fixtures.Name = "Fixtures"
fixtures.Parent = ws

local readme = Instance.new("StringValue")
readme.Name = "HarnessInfo"
readme.Value = "rbxkit harness v1 - fixtures hold ground-truth values; RbxKitHarness mutates them on a schedule"
readme.Parent = fixtures

-- BasePart fixture with distinctive ground-truth values.
-- NOTE: Position/CFrame are mutated by the harness; Color/Size/Material/
-- Transparency/Anchored/CanCollide are static ground truth.
local partFixture = Instance.new("Part")
partFixture.Name = "PartFixture"
partFixture.Size = Vector3.new(4, 6, 8)
partFixture.CFrame = CFrame.new(10, 5, -20) * CFrame.Angles(0, math.rad(30), 0)
partFixture.Color = Color3.fromRGB(12, 34, 56)
partFixture.Transparency = 0.25
partFixture.Anchored = true
partFixture.CanCollide = false
partFixture.Material = Enum.Material.Neon
partFixture.Parent = fixtures

-- WedgePart: BasePart decoder subclass inheritance (fully static).
local wedge = Instance.new("WedgePart")
wedge.Name = "WedgePartFixture"
wedge.Size = Vector3.new(4, 4, 4)
wedge.CFrame = CFrame.new(20, 5, -20)
wedge.Color = Color3.fromRGB(200, 30, 30)
wedge.Transparency = 0.5
wedge.Anchored = true
wedge.Material = Enum.Material.WoodPlanks
wedge.Parent = fixtures

-- Humanoid fixture (plain part + Humanoid child; no rig needed to read
-- props). Health is cycled by the harness; MaxHealth/WalkSpeed/JumpPower
-- are static.
local humPart = Instance.new("Part")
humPart.Name = "HumanoidFixturePart"
humPart.Size = Vector3.new(2, 2, 1)
humPart.CFrame = CFrame.new(30, 5, -20)
humPart.Anchored = true
humPart.Transparency = 1
humPart.CanCollide = false
humPart.Parent = fixtures

local humanoid = Instance.new("Humanoid")
humanoid.Name = "Humanoid"
humanoid.Health = 50
humanoid.MaxHealth = 100
humanoid.WalkSpeed = 24
humanoid.JumpPower = 64
humanoid.Parent = humPart

-- Team fixture (Team props are decode-gaps; still verifies the
-- unsupported shape). Static.
local team = Instance.new("Team")
team.Name = "TeamFixture"
team.TeamColor = BrickColor.new("Bright red")
team.Score = 42
team.Parent = ws

-- Model with nested children (tree-walk guards + instance events). Static.
local model = Instance.new("Model")
model.Name = "ModelFixture"
model.Parent = fixtures
local innerFolder = Instance.new("Folder")
innerFolder.Name = "InnerFolder"
innerFolder.Parent = model
local deepPart = Instance.new("Part")
deepPart.Name = "DeepPart"
deepPart.Size = Vector3.new(1, 1, 1)
deepPart.CFrame = CFrame.new(40, 3, -20)
deepPart.Anchored = true
deepPart.Parent = innerFolder
local nestedModel = Instance.new("Model")
nestedModel.Name = "NestedModel"
nestedModel.Parent = model
local deepPart2 = Instance.new("Part")
deepPart2.Name = "DeepPart2"
deepPart2.Size = Vector3.new(1, 1, 1)
deepPart2.CFrame = CFrame.new(41, 3, -20)
deepPart2.Anchored = true
deepPart2.Parent = nestedModel

-- Folder fixture. Static.
local folder = Instance.new("Folder")
folder.Name = "FolderFixture"
folder.Parent = fixtures
local subFolder = Instance.new("Folder")
subFolder.Name = "SubFolder"
subFolder.Parent = folder
local subPart = Instance.new("Part")
subPart.Name = "SubFolderPart"
subPart.Size = Vector3.new(1, 1, 1)
subPart.CFrame = CFrame.new(50, 3, -20)
subPart.Anchored = true
subPart.Parent = subFolder

-- All Value* subclasses. Value contents are cycled by the harness except
-- ObjectValue and DoubleConstrainedValue bounds (static).
local values = Instance.new("Folder")
values.Name = "ValueFixtures"
values.Parent = fixtures

local iv = Instance.new("IntValue")
iv.Name = "IntValueFixture"; iv.Value = -42; iv.Parent = values
local sv = Instance.new("StringValue")
sv.Name = "StringValueFixture"; sv.Value = "rbxkit-harness"; sv.Parent = values
local nv = Instance.new("NumberValue")
nv.Name = "NumberValueFixture"; nv.Value = 3.25; nv.Parent = values
local bv = Instance.new("BoolValue")
bv.Name = "BoolValueFixture"; bv.Value = true; bv.Parent = values
local v3v = Instance.new("Vector3Value")
v3v.Name = "Vector3ValueFixture"; v3v.Value = Vector3.new(1, 2, 3); v3v.Parent = values
local cfv = Instance.new("CFrameValue")
cfv.Name = "CFrameValueFixture"; cfv.Value = CFrame.new(4, 5, 6); cfv.Parent = values
local c3v = Instance.new("Color3Value")
c3v.Name = "Color3ValueFixture"; c3v.Value = Color3.fromRGB(7, 8, 9); c3v.Parent = values
local ov = Instance.new("ObjectValue")
ov.Name = "ObjectValueFixture"; ov.Value = partFixture; ov.Parent = values
local dcv = Instance.new("DoubleConstrainedValue")
dcv.Name = "DoubleConstrainedValueFixture"
dcv.MinValue = 0
dcv.MaxValue = 10
dcv.Value = 1.5
dcv.Parent = values

-- Lighting: distinctive ground-truth values. Static (harness does not
-- touch lighting). NOTE: EnvironmentalThresholdIllumination does not
-- exist on Lighting in current clients (hence supported:false at M1).
lighting.Ambient = Color3.fromRGB(25, 51, 77)
lighting.OutdoorAmbient = Color3.fromRGB(100, 100, 100)
lighting.Brightness = 3
lighting.ClockTime = 14.5

-- Workspace: distinctive FPDH. Static.
ws.FallenPartsDestroyHeight = -420

-- The harness event-generator script. Paste the contents of
-- RbxKitHarness.server.lua here (the Studio MCP multi_edit tool can
-- create it directly from that file).
local harness = Instance.new("Script")
harness.Name = "RbxKitHarness"
-- harness.Source = <contents of RbxKitHarness.server.lua>
harness.Parent = sss

return "harness place built"