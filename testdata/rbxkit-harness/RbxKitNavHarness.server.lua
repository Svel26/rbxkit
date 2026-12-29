--!nonstrict
-- RbxKitNavHarness: drives M5 dynamic obstacles and logs CollisionGroup state.
-- Install: Script (server) in ServerScriptService, named RbxKitNavHarness.

local PhysicsService = game:GetService("PhysicsService")
local RunService = game:GetService("RunService")

local nav = workspace:WaitForChild("NavFixtures")
local climb = nav:WaitForChild("ClimbingAndDynamic")
local movingPlat = climb:WaitForChild("MovingPlatform")
local movingObs = climb:WaitForChild("MovingObstacle")

local function log(fmt, ...)
	print("[RbxKitNavHarness] " .. string.format(fmt, ...))
end

for _, g in { "RbxKitPassable", "RbxKitSolid", "RbxKitSelfOnly" } do
	log("CollisionGroup %s collides with Default: %s",
		g, tostring(PhysicsService:CollisionGroupsAreCollidable(g, "Default")))
end

local t = 0
RunService.Heartbeat:Connect(function(dt)
	t = t + dt
	-- Oscillate platform smoothly between X=68 and X=80.
	local px = 74 + math.sin(t * 1.1) * 6
	movingPlat.CFrame = CFrame.new(px, 4.5, 42)
	-- Sweep obstacle across X=62..86.
	local ox = 74 + math.sin(t * 1.8) * 12
	movingObs.CFrame = CFrame.new(ox, 3, 22)
end)

log("nav harness active")
