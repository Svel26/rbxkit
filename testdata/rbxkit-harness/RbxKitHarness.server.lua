--!nonstrict
-- RbxKitHarness: timed mutation generator for rbxkit verification.
-- Every mutation prints an EXPECTED line to the server console so the
-- rbxkit event stream can be cross-checked against ground truth.
--
-- Install: Script (server) in ServerScriptService, named RbxKitHarness.
-- See README.md for the place layout and ground-truth values.

local FIXTURES = workspace:WaitForChild("Fixtures")
local VALUES = FIXTURES:WaitForChild("ValueFixtures")
local PART = FIXTURES:WaitForChild("PartFixture")
local HUM = FIXTURES:WaitForChild("HumanoidFixturePart"):WaitForChild("Humanoid")
local Players = game:GetService("Players")

local function log(fmt, ...)
	print(("[RbxKitHarness] ") .. string.format(fmt, ...))
end

task.spawn(function()
	local numPhase = 0
	while true do
		task.wait(2)
		numPhase = (numPhase + 1) % 11
		local v = numPhase * 0.5
		VALUES.NumberValueFixture.Value = v
		log("NumberValueFixture -> %s", tostring(v))
	end
end)

task.spawn(function()
	local boolState = false
	while true do
		task.wait(3)
		boolState = not boolState
		VALUES.BoolValueFixture.Value = boolState
		log("BoolValueFixture -> %s", tostring(boolState))
	end
end)

local movePoints = {
	Vector3.new(10, 5, -20),
	Vector3.new(10, 12, -20),
	Vector3.new(10, 5, -5),
}
task.spawn(function()
	local i = 0
	while true do
		task.wait(4)
		i = i % #movePoints + 1
		PART.Position = movePoints[i]
		log("PartFixture.Position -> (%s, %s, %s)",
			tostring(movePoints[i].X), tostring(movePoints[i].Y), tostring(movePoints[i].Z))
	end
end)

local healths = { 10, 90, 30, 70 }
task.spawn(function()
	local i = 0
	while true do
		task.wait(5)
		i = i % #healths + 1
		HUM.Health = healths[i]
		log("HumanoidFixture.Humanoid.Health -> %s", tostring(healths[i]))
	end
end)

local intPhases = { -42, -35, -28, -21 }
task.spawn(function()
	local i = 0
	while true do
		task.wait(7)
		i = i % #intPhases + 1
		VALUES.IntValueFixture.Value = intPhases[i]
		log("IntValueFixture -> %s", tostring(intPhases[i]))
	end
end)

local strings = { "alpha", "beta", "gamma", "delta" }
task.spawn(function()
	local i = 0
	while true do
		task.wait(11)
		i = i % #strings + 1
		VALUES.StringValueFixture.Value = strings[i]
		log("StringValueFixture -> %s", strings[i])
	end
end)

task.spawn(function()
	local vecPhase = 0
	while true do
		task.wait(13)
		vecPhase = (vecPhase + 1) % 5
		VALUES.Vector3ValueFixture.Value = Vector3.new(vecPhase * 2, 1, 1)
		log("Vector3ValueFixture -> (%s, 1, 1)", tostring(vecPhase * 2))
	end
end)

local colors = {
	Color3.fromRGB(255, 0, 0),
	Color3.fromRGB(0, 255, 0),
	Color3.fromRGB(0, 0, 255),
}
task.spawn(function()
	local i = 0
	while true do
		task.wait(17)
		i = i % #colors + 1
		VALUES.Color3ValueFixture.Value = colors[i]
		log("Color3ValueFixture -> %s", tostring(colors[i]))
	end
end)

task.spawn(function()
	local cfPhase = 0
	while true do
		task.wait(19)
		cfPhase = (cfPhase + 1) % 4
		VALUES.CFrameValueFixture.Value = CFrame.new(cfPhase * 3, 0, 0)
		log("CFrameValueFixture -> CFrame(%s, 0, 0)", tostring(cfPhase * 3))
	end
end)

task.spawn(function()
	local n = 0
	while true do
		task.wait(6)
		n = n + 1
		local tmp = Instance.new("Part")
		tmp.Name = "TempPart" .. n
		tmp.Size = Vector3.new(2, 2, 2)
		tmp.CFrame = CFrame.new(60, 3, -20 + (n % 5) * 4)
		tmp.Anchored = true
		tmp.Color = Color3.fromRGB(n * 20 % 256, 40, 60)
		tmp.Parent = FIXTURES
		log("added TempPart%d", n)
		task.wait(3)
		tmp:Destroy()
		log("removed TempPart%d", n)
	end
end)

task.spawn(function()
	local i = 0
	while true do
		task.wait(23)
		local player = Players:GetPlayers()[1]
		local character = player and player.Character
		local hum = character and character:FindFirstChildOfClass("Humanoid")
		if hum then
			i = i % #healths + 1
			hum.Health = healths[i]
			log("player %s Humanoid.Health -> %s", tostring(player.Name), tostring(healths[i]))
		end
	end
end)

log("harness active")