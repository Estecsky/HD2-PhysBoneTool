-- Blender implements the pose API; the game patch performs every physics step.
local profile = dofile("profile.lua")
local actor, world, names = {}, {}, {}
local sources, animated, positions, rotations = {}, {}, {}, {}
local updates = 0
local unit = profile.unit
local def = profile.definition
local path = "mods/lc/ias_patch_physics/profiles/v1/" .. unit
package.preload[path] = function() return profile end
package.preload["mods/lc/ias_patch_physics/contact_runtime"] = function()
    return dofile("contact_runtime.lua")
end
package.preload["mods/lc/ias_appearance/registry"] = function()
    return {physicsUnits={[actor]={world=world,id=unit}},lifeScan={members={1}},legacyTargets={}}
end
for _,b in ipairs(def.guards) do names[b[2]]=b[1] end
for _,b in ipairs(def.localBones) do names[b[6]]=b[1] end
local vector = setmetatable({to_elements=unpack}, {__call=function(_,x,y,z) return {x,y,z} end})
local quat = {to_elements=unpack}
function quat.axis_angle(axis, a)
    local s=math.sin(a*.5)
    return {axis[1]*s,axis[2]*s,axis[3]*s,math.cos(a*.5)}
end
local function rotation(t) return {t[4],t[5],t[6],t[7]} end
stingray={
    Application={can_get=function(kind,id) return kind=="lua" and id==path end, worlds=function() return {world} end},
    World={update_unit=function() updates=updates+1 end},
    Unit={alive=function() return true end,name_hash=function() return unit end,
          has_node=function(_,n) return names[n]~=nil end,node=function(_,n) return names[n] end,
          num_scene_graph_items=function() return def.count end,
          scene_graph_parent=function(_,i) return profile.parents[i] end,
          world_position=function(_,i) return sources[i] end,world_rotation=function(_,i) return rotation(sources[i]) end,
          local_position=function(_,i) return animated[i] end,local_rotation=function(_,i) return rotation(animated[i]) end,
          set_local_position=function(_,i,v) positions[i]=v end,set_local_rotation=function(_,i,q) rotations[i]=q end},
    Quaternion=quat,Vector3=vector,IdString64={to_hex=function(id) return id end}
}
local solver_error
print=function(message)
    message=tostring(message)
    -- Optional stale collider or link references are skipped by the game.
    if not message:match("^%[IAS Physics%] %x+: skipped ") then solver_error=message end
    io.stderr:write(message,"\n")
end
local physics=dofile("solver.lua")
assert(physics.version=="0.3.7.22","unexpected IAS physics version")
assert(#profile.parents==def.count,"virtual unit hierarchy size mismatch")
-- Blender owns the preview UI. Keep the game's module lifecycle and supply
-- the two panel hooks used by the base package.
package.preload["mods/lc/ias_appearance/panel"] = function()
    return {update=function() end,close=function() end}
end
local context={log=function(msg) io.stderr:write(tostring(msg),"\n") end}
physics.on_enable(context)
local function read_pose(nextnum)
    return {nextnum(),nextnum(),nextnum(),nextnum(),nextnum(),nextnum(),nextnum()}
end
io.write("READY\n")
io.flush()
for line in io.lines() do
    local iter=line:gmatch("%S+")
    local function nextnum() return assert(tonumber(iter())) end
    local dt=nextnum()
    for _,i in ipairs(profile.worldNodes) do sources[i]=read_pose(nextnum) end
    for _,b in ipairs(def.localBones) do
        if b[7] then animated[b[1]]=read_pose(nextnum) end
    end
    positions,rotations={},{}
    local before=updates
    physics.on_update(context,dt)
    assert(not solver_error,solver_error)
    assert(before+1==updates,"physics did not write the actor pose")
    local out={}
    for _,b in ipairs(def.localBones) do
        local p,q=positions[b[1]],rotations[b[1]]
        if not b[7] then
            assert(p and q,"missing solved bone transform: "..b[6])
            out[#out+1]=tostring(b[1])
            for i=1,7 do
                local v=i<=3 and p[i] or q[i-3]
                assert(v and math.abs(v)<math.huge,"non-finite solved bone transform: "..b[6])
                out[#out+1]=string.format("%.17g",v)
            end
        end
    end
    io.write("POSE ",table.concat(out," "),"\n")
    io.flush()
end
physics.on_disable(context)

