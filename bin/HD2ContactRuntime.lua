local E=rawget(_G,'stingray') or _G
local U,W=E.Unit,E.World
local Solver=(function()
-- Dance-stage secondary motion. Each actor owns its fixed-step state.
local M={}
local sqrt,max,min,abs=math.sqrt,math.max,math.min,math.abs
local Contacts=(function()
-- Contact between a tapered cloth edge and a body sphere or capsule.
local M = {}
local sqrt, abs, min, max = math.sqrt, math.abs, math.min, math.max
local tiny2 = 1e-24
local contact_slop = 1e-7

local function clamp(x, lo, hi)
    return max(lo, min(hi, x))
end

-- Minimize |p+s*v| - s*dr on one interval of the capsule projection.
local function best_parameter(px, py, pz, vx, vy, vz, dr, lo, hi)
    local speed2 = vx*vx + vy*vy + vz*vz
    if speed2 <= tiny2 then return dr > 0 and hi or lo end
    local center = -(px*vx + py*vy + pz*vz) / speed2
    if dr == 0 then return clamp(center, lo, hi) end
    if dr*dr >= speed2 then return dr > 0 and hi or lo end
    local x, y, z = px + center*vx, py + center*vy, pz + center*vz
    local shift = dr * sqrt((x*x+y*y+z*z) / (speed2*(speed2-dr*dr)))
    return clamp(center + shift, lo, hi)
end

local function degenerate_normal(dx, dy, dz, ux, uy, uz)
    local x, y, z = dy*uz-dz*uy, dz*ux-dx*uz, dx*uy-dy*ux
    local d2 = dx*dx + dy*dy + dz*dz
    local u2 = ux*ux + uy*uy + uz*uz
    local n2 = x*x + y*y + z*z
    if n2 <= 1e-14*d2*u2 then
        if u2 > d2 then dx, dy, dz = ux, uy, uz end
        if max(d2, u2) <= tiny2 then return 1, 0, 0 end
        if abs(dx) <= min(abs(dy), abs(dz)) then x, y, z = 0, dz, -dy
        elseif abs(dy) <= abs(dz) then x, y, z = -dz, 0, dx
        else x, y, z = dy, -dx, 0 end
        n2 = x*x + y*y + z*z
    end
    local inv = 1/sqrt(n2)
    return x*inv, y*inv, z*inv
end

-- Both the static and continuous tests use these finite-segment closest points.
-- Scalar coordinates also work directly with interpolated capsule geometry.
local function closestUniformSegment(px,py,pz,dx,dy,dz,ux,uy,uz,u2,ra,radius)
    local d2 = dx*dx + dy*dy + dz*dz
    local du = dx*ux + dy*uy + dz*uz
    local dp = dx*px + dy*py + dz*pz
    local up = ux*px + uy*py + uz*pz
    local t,v = 0,0
    local capProjection
    if u2<=tiny2 or (up<0 and up+du<0 and d2>tiny2) then
        capProjection=-dp
    elseif up>u2 and up+du>u2 and d2>tiny2 then
        v=1
        capProjection=du-dp
    else
        local projected=du*up-u2*dp
        if projected>0 then
            local det=d2*u2-du*du
            if det>1e-14*d2*u2 then t=projected<det and projected/det or 1 end
        end
        local along=up+du*t
        if along<0 then
            capProjection=-dp
        elseif along>u2 then
            v=1
            capProjection=du-dp
        else
            v=along/u2
        end
    end
    if capProjection and d2>tiny2 then
        if capProjection<=0 then t=0
        elseif capProjection<d2 then t=capProjection/d2
        else t=1 end
    end
    local x,y,z=px+t*dx-v*ux,py+t*dy-v*uy,pz+t*dz-v*uz
    local dist=sqrt(x*x+y*y+z*z)
    local gap=dist-ra-radius
    if dist>1e-12 then return t,v,x/dist,y/dist,z/dist,gap end
    x,y,z=degenerate_normal(dx,dy,dz,ux,uy,uz)
    return t,v,x,y,z,gap
end

local function closestPoint(px,py,pz,ux,uy,uz,u2,ra,radius)
    local v,x,y,z=0,px,py,pz
    if u2>tiny2 then
        local along=ux*px+uy*py+uz*pz
        if along>0 then
            v=along<u2 and along/u2 or 1
            x,y,z=px-v*ux,py-v*uy,pz-v*uz
        end
    end
    local dist=sqrt(x*x+y*y+z*z)
    local gap=dist-ra-radius
    if dist>1e-12 then return 0,v,x/dist,y/dist,z/dist,gap end
    x,y,z=degenerate_normal(0,0,0,ux,uy,uz)
    return 0,v,x,y,z,gap
end

function M.closest(a, b, col, ra, rb)
    local px, py, pz = a[1]-col[1], a[2]-col[2], a[3]-col[3]
    -- Project directly onto the cloth edge when the body is a sphere.
    -- Point probes and separated endpoint contacts do not need an axis.
    local ux,uy,uz
    if col[9]==0 then
        if ra==rb then
            local t,dx,dy,dz=0,0,0,0
            if a~=b then
                dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
                local projected=-(dx*px+dy*py+dz*pz)
                if projected>0 then
                    local d2=dx*dx+dy*dy+dz*dz
                    if d2>tiny2 then
                        t=projected<d2 and projected/d2 or 1
                        px,py,pz=px+t*dx,py+t*dy,pz+t*dz
                    end
                end
            end
            local dist=sqrt(px*px+py*py+pz*pz)
            local gap=dist-ra-col[8]
            if dist>1e-12 then return t,0,px/dist,py/dist,pz/dist,gap end
            px,py,pz=degenerate_normal(dx,dy,dz,0,0,0)
            return t,0,px,py,pz,gap
        end
        ux,uy,uz=0,0,0
    else
        ux,uy,uz=col[4],col[5],col[6]
    end
    local u2 = col.axis2 or (ux*ux + uy*uy + uz*uz)
    if a==b and ra==rb then return closestPoint(px,py,pz,ux,uy,uz,u2,ra,col[8]) end
    local dx, dy, dz = b[1]-a[1], b[2]-a[2], b[3]-a[3]
    if ra==rb then return closestUniformSegment(px,py,pz,dx,dy,dz,ux,uy,uz,u2,ra,col[8]) end
    local v0, vd = 0, 0
    local cut1, cut2 = 1, 1
    if u2 > tiny2 then
        v0 = (px*ux + py*uy + pz*uz)/u2
        vd = (dx*ux + dy*uy + dz*uz)/u2
        -- Most cloth edges project wholly onto one cap or the interior.
        -- Only a boundary crossing needs interval cuts and divisions.
        local v1=v0+vd
        if (v0<0 and v1>0) or (v1<0 and v0>0) or
           (v0<1 and v1>1) or (v1<1 and v0>1) then
            cut1, cut2 = clamp(-v0/vd, 0, 1), clamp((1-v0)/vd, 0, 1)
            if cut1 > cut2 then cut1, cut2 = cut2, cut1 end
        end
    end
    local t, v, nx, ny, nz, gap, distance = 0, 0, 0, 0, 0, math.huge, 0
    local dr, lo = rb-ra, 0
    for part = 1, 3 do
        local hi = part == 1 and cut1 or (part == 2 and cut2 or 1)
        if hi > lo then
            -- The closest body point is the start cap, the axis interior,
            -- or the end cap throughout this interval.
            local middle = v0 + vd*(lo+hi)*0.5
            local off, slope = 0, 0
            if middle >= 1 then off = 1
            elseif middle > 0 then off, slope = v0, vd end
            local s = best_parameter(px-off*ux, py-off*uy, pz-off*uz,
                                     dx-slope*ux, dy-slope*uy, dz-slope*uz, dr, lo, hi)
            local body = clamp(v0+vd*s, 0, 1)
            local x, y, z = px+s*dx-body*ux, py+s*dy-body*uy, pz+s*dz-body*uz
            local dist = sqrt(x*x+y*y+z*z)
            local g = dist - (ra + dr*s) - col[8]
            if g < gap then
                t, v, nx, ny, nz, gap, distance = s, body, x, y, z, g, dist
            end
        end
        if hi == 1 then break end
        lo = hi
    end
    if distance > 1e-12 then
        local inv = 1/distance
        return t, v, nx*inv, ny*inv, nz*inv, gap
    end
    nx, ny, nz = degenerate_normal(dx, dy, dz, ux, uy, uz)
    return t, v, nx, ny, nz, gap
end

function M.near(a, b, c, ra, rb)
    local box=c.box
    local x,lo,hi=a[1],box[1],box[4]
    if x+ra<lo and b[1]+rb<lo then return false,-1 end
    if x-ra>hi and b[1]-rb>hi then return false,1 end
    local y=a[2];lo,hi=box[2],box[5]
    if y+ra<lo and b[2]+rb<lo then return false,-2 end
    if y-ra>hi and b[2]-rb>hi then return false,2 end
    local z=a[3];lo,hi=box[3],box[6]
    if z+ra<lo and b[3]+rb<lo then return false,-3 end
    if z-ra>hi and b[3]-rb>hi then return false,3 end
    return true
end

-- A bone translates linearly and rotates on the shortest quaternion arc.
-- For its offset endpoint, |p''(t)| = lever * angle^2. Dividing by 8*n^2
-- bounds the distance to the time-matched chord on each of n intervals.
local function arc_motion(p,q,row,i)
    local x,y,z = row[i],row[i+1],row[i+2]
    if x==0 and y==0 and z==0 then return 0,0,1 end
    if p[4]==q[4] and p[5]==q[5] and p[6]==q[6] and p[7]==q[7] then return 0,0,1 end
    local dot = p[4]*q[4]+p[5]*q[5]+p[6]*q[6]+p[7]*q[7]
    local sign = dot<0 and -1 or 1
    local half = math.acos(min(1,abs(dot)))
    if half<1e-8 then return 0,0,sign end
    -- Vector part of conjugate(p)*q gives the axis in p's local frame.
    local ax = p[7]*q[4]-p[4]*q[7]-p[5]*q[6]+p[6]*q[5]
    local ay = p[7]*q[5]+p[4]*q[6]-p[5]*q[7]-p[6]*q[4]
    local az = p[7]*q[6]-p[4]*q[5]+p[5]*q[4]-p[6]*q[7]
    local axis2 = ax*ax+ay*ay+az*az
    if axis2<=tiny2 then return 0,0,sign end
    local cx,cy,cz = y*az-z*ay,z*ax-x*az,x*ay-y*ax
    local lever = sqrt((cx*cx+cy*cy+cz*cz)/axis2)
    return 0.5*lever*half*half,half,sign
end

local function bone_point(p,q,row,i,t,half,sign,inv_sin)
    local l,r = 1-t,t*sign
    if half~=0 then
        l,r = math.sin((1-t)*half)*inv_sin,math.sin(t*half)*inv_sin*sign
    end
    local x,y,z,w = l*p[4]+r*q[4],l*p[5]+r*q[5],l*p[6]+r*q[6],l*p[7]+r*q[7]
    local vx,vy,vz = row[i],row[i+1],row[i+2]
    local ax,ay,az = 2*(y*vz-z*vy),2*(z*vx-x*vz),2*(x*vy-y*vx)
    return p[1]+t*(q[1]-p[1])+vx+w*ax+y*az-z*ay,
           p[2]+t*(q[2]-p[2])+vy+w*ay+z*ax-x*az,
           p[3]+t*(q[3]-p[3])+vz+w*az+x*ay-y*ax
end

local function include_body(bounds,c,pad,first)
    local radius=c[8]+pad+contact_slop
    for i=1,3 do
        local endp=c[i]+(c[9]==1 and c[i+3] or 0)
        local lo,hi=min(c[i],endp)-radius,max(c[i],endp)+radius
        bounds[i]=first and lo or min(bounds[i],lo)
        bounds[i+3]=first and hi or max(bounds[i+3],hi)
    end
end

function M.prepare(old_poses,poses,row,old,col)
    if col[9]==2 then
        col.bounds,col.arcSamples,col.sweepPadding=nil,nil,0
        return
    end
    col.chordsReady=false
    local bounds=col.bounds or {}
    col.bounds=bounds
    col.axis2=col[9]==0 and 0 or col[4]*col[4]+col[5]*col[5]+col[6]*col[6]
    col.box=col.box or {}
    local box,r=col.box,col[8]+contact_slop
    for i=1,3 do
        local start,delta=col[i],col[9]==1 and col[i+3] or 0
        if delta<0 then
            box[i],box[i+3]=start+delta-r,start+r
        else
            box[i],box[i+3]=start-r,start+delta+r
        end
    end
    -- Segment support witnesses can use either capsule endpoint in world coordinates.
    col.supportRoundoff=1e-12*(max(-box[1],box[4])+max(-box[2],box[5])+max(-box[3],box[6]))
    if not old_poses then
        col.arcSamples,col.sweepPadding=nil,0
        for i=1,6 do bounds[i]=col.box[i] end
        return bounds
    end
    local pa,qa=old_poses[row[1]],poses[row[1]]
    local ea,ha,sa=arc_motion(pa,qa,row,3)
    local pb,qb,eb,hb,sb
    if col[9]==1 then
        pb,qb=old_poses[row[2]],poses[row[2]]
        eb,hb,sb=arc_motion(pb,qb,row,6)
    end
    local error_bound=max(ea,eb or 0)
    local tolerance=clamp(col[8]*.02,1e-5,.0005)
    local steps=1
    if error_bound>tolerance then steps=min(math.ceil(sqrt(error_bound/tolerance)),32) end
    local pad=error_bound/(steps*steps)
    col.sweepPadding=pad
    if not old.box then old.box={};include_body(old.box,old,0,true) end
    for i=1,3 do
        bounds[i]=min(old.box[i],col.box[i])-pad
        bounds[i+3]=max(old.box[i+3],col.box[i+3])+pad
    end
    if steps==1 then
        col.arcSamples=nil
        return bounds
    end
    -- Only subdivided sweeps need spherical interpolation weights.
    local ia=ha~=0 and 1/math.sin(ha) or 0
    local ib=hb and hb~=0 and 1/math.sin(hb) or 0
    -- Keep the last subdivision array across straight sweeps. Only active
    -- arcs are exposed to collision queries.
    local samples=col.arcCache or {}
    col.arcCache,col.arcSamples=samples,samples
    for k=1,steps-1 do
        local t=k/steps
        local c=samples[k] or {}
        samples[k]=c
        c[1],c[2],c[3]=bone_point(pa,qa,row,3,t,ha,sa,ia)
        c[4],c[5],c[6]=0,0,0
        if col[9]==1 then
            local x,y,z=bone_point(pb,qb,row,6,t,hb,sb,ib)
            c[4],c[5],c[6]=x-c[1],y-c[2],z-c[3]
        end
        c[8],c[9]=old[8]+(col[8]-old[8])*t,col[9]
        include_body(bounds,c,pad,false)
    end
    for k=#samples,steps,-1 do samples[k]=nil end
    return bounds
end

-- A moving body has the same chord bounds for every cloth edge. Build
-- each interval lazily when the complete arc first reaches a candidate.
local function chordBounds(c,cn,box)
    for i=1,3 do
        local start,finish=c[i],cn[i]
        local tail=start+(c[9]==1 and c[i+3] or 0)
        local endTail=finish+(cn[9]==1 and cn[i+3] or 0)
        box[i]=min(min(start,tail)-c[8],min(finish,endTail)-cn[8])-contact_slop
        box[i+3]=max(max(start,tail)+c[8],max(finish,endTail)+cn[8])+contact_slop
    end
    return box
end

local function withinSweep(a,b,an,bn,box,ra,rb)
    if a==b and an==bn and ra==rb then
        for i=1,3 do
            local x,y,lo,hi=a[i],an[i],box[i],box[i+3]
            if (x+ra<lo and y+ra<lo) or (x-ra>hi and y-ra>hi) then return false end
        end
        return true
    end
    for i=1,3 do
        local x,lo,hi=a[i],box[i],box[i+3]
        if x+ra<lo then
            if b[i]+rb<lo and an[i]+ra<lo and bn[i]+rb<lo then return false end
        elseif x-ra>hi and b[i]-rb>hi and an[i]-ra>hi and bn[i]-rb>hi then return false end
    end
    return true
end

-- Linear motion for both cloth endpoints and both body endpoints. Swept AABBs
-- bypass the narrow phase entirely for distant pairs. Scratch is shared only
-- inside this synchronous Lua call and never escapes in a contact.
local edge_a, edge_b, body = {}, {}, {}
local function closest_at(a,b,an,bn,c,cn,time,ra,rb)
    for i = 1,3 do
        edge_a[i] = a[i]+(an[i]-a[i])*time
        body[i] = c[i]+(cn[i]-c[i])*time
        body[i+3] = c[i+3]+(cn[i+3]-c[i+3])*time
    end
    body[8], body[9] = c[8]+(cn[8]-c[8])*time, c[9]
    -- Preserve point probes through interpolation so closest can use its point path.
    if a==b and an==bn then return M.closest(edge_a,edge_a,body,ra,rb) end
    edge_b[1]=b[1]+(bn[1]-b[1])*time
    edge_b[2]=b[2]+(bn[2]-b[2])*time
    edge_b[3]=b[3]+(bn[3]-b[3])*time
    return M.closest(edge_a,edge_b,body,ra,rb)
end

local function final_support(an,bn,cn,ra,rb,nx,ny,nz)
    local cx,cy,cz=cn[1],cn[2],cn[3]
    local start = (an[1]-cx)*nx + (an[2]-cy)*ny + (an[3]-cz)*nz-ra
    if an~=bn or ra~=rb then
        local tail = (bn[1]-cx)*nx + (bn[2]-cy)*ny + (bn[3]-cz)*nz-rb
        if tail<start then start=tail end
    end
    if cn[9]==1 then
        local axis = cn[4]*nx+cn[5]*ny+cn[6]*nz
        if axis>0 then start=start-axis end
    end
    return start-cn[8]
end
M.support=final_support

local function find_linear(a,b,an,bn,c,cn,ra,rb)
    local time = 0
    local s,v,nx,ny,nz,gap = M.closest(a,b,c,ra,rb)
    if gap <= contact_slop then
        local inward = cn[8]-c[8]
        for i = 1,3 do
            local normal = i == 1 and nx or (i == 2 and ny or nz)
            local cloth_delta = (1-s)*(an[i]-a[i])+s*(bn[i]-b[i])
            local body_delta = cn[i]-c[i] + (c[9] == 1 and v*(cn[i+3]-c[i+3]) or 0)
            inward = inward + (body_delta-cloth_delta)*normal
        end
        if inward > 1e-12 then return s,v,nx,ny,nz end
        -- An initially overlapping pair is also handled by discrete projection.
        -- On an initial touch we still look ahead for a different approaching
        -- endpoint when the shape rotates out of its original supporting plane.
        if gap < -contact_slop or final_support(an,bn,cn,ra,rb,nx,ny,nz) >= -contact_slop then return end
        time = 1e-6
        s,v,nx,ny,nz,gap = closest_at(a,b,an,bn,c,cn,time,ra,rb)
    end
    -- Project the remaining interval onto each separating normal. Terminal
    -- endpoints are fixed throughout conservative advancement.
    local ax,ay,az=an[1]-cn[1],an[2]-cn[2],an[3]-cn[3]
    local bx,by,bz=bn[1]-cn[1],bn[2]-cn[2],bn[3]-cn[3]
    local ux,uy,uz=cn[4],cn[5],cn[6]
    local capsule=cn[9]==1
    local edge=an~=bn or ra~=rb
    local radius=cn[8]
    -- Reuse endpoint velocities through grazing contacts; a sweep can need
    -- several conservative advances before the separating normal converges.
    -- A sphere is a zero-axis capsule. Keep both uniform-radius sweeps in
    -- scalar coordinates. Only tapered edges need the general interpolator.
    local uniform=ra==rb
    local startAX,startAY,startAZ,deltaAX,deltaAY,deltaAZ,startBX,startBY,startBZ,deltaBX,deltaBY,deltaBZ
    local startBodyX,startBodyY,startBodyZ,deltaBodyX,deltaBodyY,deltaBodyZ,startAxisX,startAxisY,startAxisZ,deltaAxisX,deltaAxisY,deltaAxisZ
    local startRadius,deltaRadius
    for pass = 1,32 do
        local finish=ax*nx+ay*ny+az*nz-ra
        if edge then
            local tail=bx*nx+by*ny+bz*nz-rb
            if tail<finish then finish=tail end
        end
        if capsule then
            local along=ux*nx+uy*ny+uz*nz
            if along>0 then finish=finish-along end
        end
        finish=finish-radius
        if finish >= 0 and gap >= 0 then return end
        if gap <= contact_slop or pass == 32 then return s,v,nx,ny,nz end
        local next_time = time + (1-time)*gap/(gap-finish)
        if next_time <= time then return s,v,nx,ny,nz end
        time = next_time
        local oldx, oldy, oldz = nx, ny, nz
        local sampleRadius
        if uniform then
            if not startAX then
                startAX,startAY,startAZ=a[1],a[2],a[3]
                deltaAX,deltaAY,deltaAZ=an[1]-startAX,an[2]-startAY,an[3]-startAZ
                if a~=b or edge then
                    startBX,startBY,startBZ=b[1],b[2],b[3]
                    deltaBX,deltaBY,deltaBZ=bn[1]-startBX,bn[2]-startBY,bn[3]-startBZ
                end
                startBodyX,startBodyY,startBodyZ=c[1],c[2],c[3]
                deltaBodyX,deltaBodyY,deltaBodyZ=cn[1]-startBodyX,cn[2]-startBodyY,cn[3]-startBodyZ
                if capsule then
                    startAxisX,startAxisY,startAxisZ=c[4],c[5],c[6]
                    deltaAxisX,deltaAxisY,deltaAxisZ=ux-startAxisX,uy-startAxisY,uz-startAxisZ
                end
                startRadius,deltaRadius=c[8],radius-c[8]
            end
            local x,y,z=startAX+deltaAX*time,startAY+deltaAY*time,startAZ+deltaAZ*time
            local px,py,pz=x-(startBodyX+deltaBodyX*time),y-(startBodyY+deltaBodyY*time),z-(startBodyZ+deltaBodyZ*time)
            local lx,ly,lz,axis2=0,0,0,0
            if capsule then
                lx,ly,lz=startAxisX+deltaAxisX*time,startAxisY+deltaAxisY*time,startAxisZ+deltaAxisZ*time
                axis2=lx*lx+ly*ly+lz*lz
            end
            sampleRadius=startRadius+deltaRadius*time
            if a==b and not edge then
                s,v,nx,ny,nz,gap=closestPoint(px,py,pz,lx,ly,lz,axis2,ra,sampleRadius)
            else
                s,v,nx,ny,nz,gap=closestUniformSegment(px,py,pz,startBX+deltaBX*time-x,startBY+deltaBY*time-y,startBZ+deltaBZ*time-z,
                    lx,ly,lz,axis2,ra,sampleRadius)
            end
        else
            s,v,nx,ny,nz,gap=closest_at(a,b,an,bn,c,cn,time,ra,rb)
            sampleRadius=body[8]
        end
        -- With two zero-radius shapes the impact itself has no unique normal.
        if ra+(rb-ra)*s+sampleRadius <= contact_slop and abs(gap) <= contact_slop then
            return s,v,oldx,oldy,oldz
        end
    end
end

local bodyBox={}
local cloth_a,cloth_b={{},{}},{{},{}}
function M.find(a,b,an,bn,c,cn,ra,rb,terminalNear)
    local samples,pad=cn.arcSamples,cn.sweepPadding or 0
    -- prepare already bounds the whole moving capsule, including rotation
    -- padding. Test the four swept cloth endpoints against it once per pair.
    local bounds=cn.bounds
    if not bounds then
        if withinSweep(a,b,an,bn,chordBounds(c,cn,bodyBox),ra,rb) then return find_linear(a,b,an,bn,c,cn,ra,rb) end
        return
    end
    if not terminalNear and not withinSweep(a,b,an,bn,bounds,ra,rb) then return end
    if not samples then return find_linear(a,b,an,bn,c,cn,ra+pad,rb+pad) end
    local point=a==b and an==bn and ra==rb
    local a0,b0,c0=a,b,c
    local steps=#samples+1
    local intervals=cn.chords
    if not cn.chordsReady then
        intervals=intervals or {}
        cn.chords=intervals
        local previous=c
        for k=1,steps do
            local nextCol=samples[k] or cn
            intervals[k]=chordBounds(previous,nextCol,intervals[k] or {})
            previous=nextCol
        end
        cn.chordsReady=true
    end
    local rA,rB=ra+pad,rb+pad
    for k=1,steps do
        local a1,b1,c1=an,bn,cn
        if k<steps then
            local slot=k%2+1
            a1,b1,c1=cloth_a[slot],cloth_b[slot],samples[k]
            local t=k/steps
            a1[1],a1[2],a1[3]=a[1]+t*(an[1]-a[1]),a[2]+t*(an[2]-a[2]),a[3]+t*(an[3]-a[3])
            if point then b1=a1
            else
                b1[1],b1[2],b1[3]=b[1]+t*(bn[1]-b[1]),b[2]+t*(bn[2]-b[2]),b[3]+t*(bn[3]-b[3])
            end
        end
        if withinSweep(a0,b0,a1,b1,intervals[k],rA,rB) then
            local s,v,nx,ny,nz=find_linear(a0,b0,a1,b1,c0,c1,rA,rB)
            if s then return s,v,nx,ny,nz end
        end
        a0,b0,c0=a1,b1,c1
    end
end

return M

end)()
local function rotateBy(i,j,k,w,x,y,z)
    local a,b,c=2*(j*z-k*y),2*(k*x-i*z),2*(i*y-j*x)
    return x+w*a+j*c-k*b,y+w*b+k*a-i*c,z+w*c+i*b-j*a
end
local function rotate(q,x,y,z)
    return rotateBy(q[4],q[5],q[6],q[7],x,y,z)
end
local function point(q,x,y,z)
    local a,b,c=rotate(q,x,y,z)
    return a+q[1],b+q[2],c+q[3]
end
local function direction(x,y,z,fx,fy,fz)
    local d=x*x+y*y+z*z
    if d<1e-14 then return fx,fy,fz end
    d=1/sqrt(d);return x*d,y*d,z*d
end
-- Shortest rotation from normalized a to normalized b.
local function swing(x,y,z,a,b,c)
    local s=1+x*a+y*b+z*c
    if s<1e-7 then
        if math.abs(x)<.8 then a,b,c=direction(0,z,-y,0,0,1)
        else a,b,c=direction(-z,0,x,0,0,1) end
        return a,b,c,0
    end
    local i,j,k=y*c-z*b,z*a-x*c,x*b-y*a
    local n=1/sqrt(i*i+j*j+k*k+s*s)
    return i*n,j*n,k*n,s*n
end
local function multiply(out,i,j,k,w,src)
    local a,b,c,d=src[4],src[5],src[6],src[7]
    out[4],out[5],out[6],out[7]=w*a+i*d+j*c-k*b,w*b-i*c+j*d+k*a,w*c+i*b-j*a+k*d,w*d-i*a-j*b-k*c
end
local function updateColliderBounds(profile,n,box)
    -- Keep the candidate list until the sweep escapes its neighbourhood.
    local fat=profile.fat[n]
    if not fat[1] or box[1]<fat[1] or box[2]<fat[2] or box[3]<fat[3] or
        box[4]>fat[4] or box[5]>fat[5] or box[6]>fat[6] then
        -- Once contact locks the clock, a tighter neighbourhood excludes
        -- more unrelated pairs. The bound still contains the complete sweep.
        local margin=profile.clockGuard and profile.clockGuard.fixed and .005 or .015
        for axis=1,3 do fat[axis],fat[axis+3]=box[axis]-margin,box[axis+3]+margin end
        profile.generation=profile.generation+1
    end
end

local function collider_points(profile,poses,fixed,historyOnly,shared)
    local previous=profile.previousPose
    profile.sweepStart=previous
    if fixed and fixed.sweepStart==previous then
        if not profile.ownCols then profile.ownCols,profile.ownOldCols=profile.cols,profile.oldCols end
        profile.cols,profile.oldCols=fixed.cols,fixed.oldCols
        for i=1,#profile.colliders do
            local n=profile.colliders[i]
            local c=profile.cols[n]
            if c[9]~=2 and not c.inside then updateColliderBounds(profile,n,c.bounds) end
        end
        profile.previousPose,profile.stationary=poses,previous==poses
        return
    end
    if profile.ownCols then
        -- The fixed solver can recycle its buffers at the next render frame.
        -- Regenerate the end of the previous display sweep from its protected
        -- animation sample only when the next interval actually diverges.
        profile.cols,profile.oldCols=profile.ownCols,profile.ownOldCols
        profile.ownCols,profile.ownOldCols=nil,nil
        profile.previousPose,profile.stationary=nil,false
        if previous then collider_points(profile,previous,nil,true) end
        profile.sweepStart=previous
    end
    local same=profile.previousPose==poses
    if same and profile.stationary then return end
    -- The first repeated pose still has to retire the last moving sweep.
    -- After that both capsule buffers describe the same stationary sample.
    profile.stationary=same
    profile.oldCols,profile.cols=profile.cols,profile.oldCols
    -- Only the live input can share an animated body across independent
    -- readers. A fractional step and the previous endpoint have private poses.
    local state=profile.sampleState
    local cache
    if not historyOnly and state and state.frameSample==poses then
        shared=state.sampledCols
        cache=state.frameBodies
    end
    local map=shared and profile.def.sharedCols
    for _,n in ipairs(profile.colliders) do
        local s=profile.def.cols[n]
        local c=profile.cols[n]
        local source=cache and cache[n] or map and shared[map[n]]
        if source then
            c[1],c[2],c[3]=source[1],source[2],source[3]
        else
            c[1],c[2],c[3]=point(poses[s[1]],s[3],s[4],s[5])
        end
        c[8]=s[9];c[9]=s[10];c.inside=s[11]
        if c[9]==2 then
            if source then c[4],c[5],c[6]=source[4],source[5],source[6]
            else c[4],c[5],c[6]=direction(rotate(poses[s[1]],s[6],s[7],s[8])) end
        else
            if c[9]==0 then c[4],c[5],c[6]=0,0,0
            elseif source then c[4],c[5],c[6]=source[4],source[5],source[6]
            else
                local bx,by,bz=point(poses[s[2]],s[6],s[7],s[8])
                c[4],c[5],c[6]=bx-c[1],by-c[2],bz-c[3]
            end
            if c.inside then
                local len=c[4]^2+c[5]^2+c[6]^2
                c[7]=len>1e-12 and 1/len or 0
            elseif not profile.swingBodies or profile.swingBodies[n] then
                Contacts.prepare(profile.previousPose,poses,s,profile.oldCols[n],c)
                c.rootX=nil
                local pieces=c.arcSamples and #c.arcSamples+1 or 1
                c.contactPad=c.sweepPadding*(pieces*pieces+2)+1e-6
                c.worldRoundoff=(abs(c[1])+abs(c[2])+abs(c[3]))*1e-12
                if not historyOnly then updateColliderBounds(profile,n,c.bounds) end
            end
        end
        if cache and not source then cache[n]=c end
    end
    profile.previousPose=poses
end
local pushEdge
-- HD2PHY1 joint limits and coupled constraints. Inserted inside Solver by build.py.
local function sub(a,b) return {a[1]-b[1],a[2]-b[2],a[3]-b[3]} end
local function add(a,b) return {a[1]+b[1],a[2]+b[2],a[3]+b[3]} end
local function scale(v,s) return {v[1]*s,v[2]*s,v[3]*s} end
local function dot(a,b) return a[1]*b[1]+a[2]*b[2]+a[3]*b[3] end
local function cross(a,b)
    return {a[2]*b[3]-a[3]*b[2],a[3]*b[1]-a[1]*b[3],a[1]*b[2]-a[2]*b[1]}
end
local function norm(v) return sqrt(dot(v,v)) end
local function unit(v,fallback)
    local n=norm(v)
    return n>1e-7 and scale(v,1/n) or fallback
end
local function orthogonal(v)
    return unit(cross(v,math.abs(v[1])<.8 and {1,0,0} or {0,1,0}),{0,0,1})
end
local function planar(v,n) return sub(v,scale(n,dot(v,n))) end
local function clamp(x,lo,hi) return max(lo,min(x,hi)) end
local function orientedLimit(desired,candidate,axis,j)
    axis=unit(axis,{1,0,0})
    if j[11]=="HINGE" then
        desired=unit(planar(desired,axis),orthogonal(axis))
        candidate=unit(planar(candidate,axis),desired)
        local angle=clamp(math.atan2(dot(axis,cross(desired,candidate)),dot(desired,candidate)),-j[12],j[12])
        return add(scale(desired,math.cos(angle)),scale(cross(axis,desired),math.sin(angle)))
    end
    local cosine=clamp(dot(desired,candidate),-1,1)
    local tx=unit(planar(axis,desired),orthogonal(desired))
    local radial=unit(planar(candidate,desired),tx)
    local x,y=dot(radial,tx),dot(radial,cross(desired,tx))
    local denom=0
    for i,v in ipairs({x,y}) do
        if math.abs(v)>1e-6 then
            if j[11+i]<=1e-6 then return desired end
            denom=denom+(v/j[11+i])^2
        end
    end
    local limit=denom>0 and min(math.pi,1/sqrt(denom)) or math.pi
    if math.acos(cosine)<=limit then return candidate end
    return add(scale(desired,math.cos(limit)),scale(radial,math.sin(limit)))
end

local function shift(state,offset,weight)
    for i=1,3 do state[i]=state[i]+offset[i]*weight end
    if state.revision then state.revision=state.revision+1 end
end
-- Evaluate a virtual row on the original bone chain. Sample the live
-- endpoints again before each edge, since a preceding edge may move them.
local function samplePosition(out,a,b,t)
    out[1]=a[1]+(b[1]-a[1])*t
    out[2]=a[2]+(b[2]-a[2])*t
    out[3]=a[3]+(b[3]-a[3])*t
end

-- Match roots and tips exactly. Between them interpolate by fractional
-- joint index; no extra bone, simulation history or engine output is needed.
local function stripGrid(p,states,joints,count)
    if #states==count then return states,joints end
    local points,ids={},{}
    for n=1,count do
        local numerator=(n-1)*(#states-1)
        local index=1+math.floor(numerator/(count-1))
        local t=(numerator%(count-1))/(count-1)
        if t==0 then
            points[n],ids[n]=states[index],joints[index]
        else
            -- The root rotates but its position is pinned.
            local u=index==1 and 0 or 1-t
            local v={a=states[index],b=states[index+1],t=t,u=u,mass=u*u+t*t,
                     idA=joints[index][1][1],idB=joints[index+1][1][1],samplePose={}}
            points[n],ids[n]=v,joints[index]
            p.stripSamples=p.stripSamples or {}
            p.stripSamples[#p.stripSamples+1]=v
        end
    end
    return points,ids
end

local function moveSample(k,x,y,z)
    local a,b,u,t=k.a,k.b,k.u,k.t
    a[1],a[2],a[3]=a[1]+x*u,a[2]+y*u,a[3]+z*u
    b[1],b[2],b[3]=b[1]+x*t,b[2]+y*t,b[3]+z*t
    if a.revision and u~=0 then a.revision=a.revision+1 end
    if b.revision then b.revision=b.revision+1 end
end

-- Bind once per instance. Neither link definitions nor shared bone rows own
-- writable solver state. Keep the original horizontal / diagonal edge order.
local function bindLinks(p)
    local chains=p.authoredChains or p.chains
    local links,frames,seen={},{},{}
    p.links,p.stripRows=links,frames
    for index,link in ipairs(p.def.links) do
        local a,b=chains[link[1]],chains[link[2]]
        local ja,jb=p.def.chains[link[1]].j,p.def.chains[link[2]].j
        local row={source=link,a=a,b=b,strength=link[3],limit=link[4]}
        links[index]=row
        row.segmentVisits=(p.def.chains[link[1]].segment_count or 0)>0 or (p.def.chains[link[2]].segment_count or 0)>0
        if link[5] then
            local edges={}
            row.edges=edges
            local count=max(#a,#b)
            a,ja=stripGrid(p,a,ja,count)
            b,jb=stripGrid(p,b,jb,count)
            local function edge(i,j,band)
                edges[#edges+1]={a[i],b[j],ja[i][1][1],jb[j][1][1],
                    1-.8*band,1+.8*band,i>1,j>1}
                if a[i].mass or b[j].mass then
                    -- Project the gradient onto movable real joints. The two
                    -- interpolation weights enter the denominator squared.
                    local ma=a[i].mass or (i>1 and 1 or 0)
                    local mb=b[j].mass or (j>1 and 1 or 0)
                    edges[#edges].inverseMass=1/(ma+mb)
                end
            end
            for i=2,#a do
                edge(i,i,.05)
                edge(i-1,i,.08)
                edge(i,i-1,.08)
            end
            for side=1,2 do
                local ci,peer=link[side],link[3-side]
                if not seen[ci] then
                    seen[ci]=true
                    local ch=p.def.chains[ci]
                    local across,other=stripGrid(p,chains[peer],p.def.chains[peer].j,#ch.j)
                    local start=ch.root_swing and 1 or 2
                    for i=start,#ch.j do
                        local j=i<#ch.j and i+1 or i-1
                        frames[#frames+1]={chains[ci][i],chains[ci][j],across[i],across[j],
                            ch.j[i][1][1],ch.j[j][1][1],other[i][1][1],other[j][1][1],
                            states=chains[ci],tip=i==#ch.j,swingRoot=ch.root_swing,reverse=i==#ch.j and i>start}
                    end
                end
            end
        else
            local count=#a+#b-2
            row.weightA,row.weightB=(#b-1)/count,-(#a-1)/count
            row.ja,row.jb=ja,jb
        end
    end
end

-- Rest distances can change under a pose driver. Resolve them once per pose.
-- A display sample may reuse its fixed counterpart only for identical deltas.
local function prepareLinks(p,poses,fixed)
    if not p.links then bindLinks(p) end
    if p.stripSamples then
        for _,k in ipairs(p.stripSamples) do
            samplePosition(k.samplePose,poses[k.idA],poses[k.idB],k.t)
        end
    end
    local shared=fixed and fixed.links
    for i=1,#p.links do
        local link=p.links[i]
        local edges=link.edges
        if edges and shared and fixed.targets==poses then
            -- The renderer and fixed clock are sampling the same immutable
            -- targets. Keep each clock's particles and share only geometry.
            local previous=shared[i].edges
            for n=1,#edges do
                local edge,src=edges[n],previous[n]
                edge.rx,edge.ry,edge.rz=src.rx,src.ry,src.rz
                edge.length,edge[9],edge[10]=src.length,src[9],src[10]
            end
        elseif edges then
            for n=1,#edges do
                local edge=edges[n]
                local a=edge[1].samplePose or poses[edge[3]]
                local b=edge[2].samplePose or poses[edge[4]]
                local x,y,z=b[1]-a[1],b[2]-a[2],b[3]-a[3]
                local r
                if edge.rx==x and edge.ry==y and edge.rz==z then
                    r=edge.length
                else
                    r=sqrt(x*x+y*y+z*z)
                end
                edge.rx,edge.ry,edge.rz=x,y,z
                if edge.length~=r then
                    edge.length=r
                    edge[9],edge[10]=r*edge[5],r*edge[6]
                end
            end
        end
    end
end

local function averageDisplacement(states,joints,poses)
    local x,y,z=0,0,0
    for i=2,#states do
        local v,r=states[i],poses[joints[i][1][1]]
        x,y,z=x+(v[1]-r[1]),y+(v[2]-r[2]),z+(v[3]-r[3])
    end
    local inv=1/(#states-1)
    return x*inv,y*inv,z*inv
end

-- Each side receives a uniform translation. Compute the weighted offset
-- once, preserving contact revision counters on the swept solver.
local function translateChain(states,x,y,z,weight)
    x,y,z=x*weight,y*weight,z*weight
    for n=2,#states do
        local k=states[n]
        k[1],k[2],k[3]=k[1]+x,k[2]+y,k[3]+z
        if k.revision then k.revision=k.revision+1 end
    end
end

local function linkProjection(link,poses,gain)
    local edges=link.edges
    local strength,limit=gain or link.strength,link.limit
    if not edges then
        local a,b=link.a,link.b
        local bx,by,bz=averageDisplacement(b,link.jb,poses)
        local ax,ay,az=averageDisplacement(a,link.ja,poses)
        local x,y,z=bx-ax,by-ay,bz-az
        local length=sqrt(x*x+y*y+z*z)
        if length<1e-8 then return 0 end
        local amount=min(strength,limit/length)
        x,y,z=x*amount,y*amount,z*amount
        translateChain(a,x,y,z,link.weightA)
        translateChain(b,x,y,z,link.weightB)
        return sqrt(x*x+y*y+z*z)
    end
    local residual=0
    local segmentVisits=link.segmentVisits
    for i=1,#edges do
        local edge=edges[i]
        local left,right=edge[1],edge[2]
        if edge.inverseMass then
            if left.mass then samplePosition(left,left.a,left.b,left.t) end
            if right.mass then samplePosition(right,right.a,right.b,right.t) end
        end
        local dx,dy,dz=right[1]-left[1],right[2]-left[2],right[3]-left[3]
        local d=sqrt(dx*dx+dy*dy+dz*dz)
        local lo,hi=edge[9],edge[10]
        if d<lo or d>hi or limit<0 then
            local correction=(d-(d<lo and lo or hi))*strength
            if correction>limit then correction=limit end
            if correction< -limit then correction=-limit end
            local inv
            if d>1e-7 then
                inv=1/d
            elseif edge.length>1e-7 then
                dx,dy,dz=edge.rx,edge.ry,edge.rz
                inv=1/edge.length
            else
                dx,dy,dz,inv=1,0,0,1
            end
            local moveA,moveB=edge[7],edge[8]
            local amount=moveA and moveB and correction/2 or correction
            if edge.inverseMass then amount=correction*edge.inverseMass end
            dx,dy,dz=dx*inv*amount,dy*inv*amount,dz*inv*amount
            if left.mass then moveSample(left,dx,dy,dz)
            elseif moveA then
                left[1],left[2],left[3]=left[1]+dx,left[2]+dy,left[3]+dz
                if left.revision then left.revision=left.revision+1 end
            end
            if right.mass then moveSample(right,-dx,-dy,-dz)
            elseif moveB then
                right[1],right[2],right[3]=right[1]-dx,right[2]-dy,right[3]-dz
                if right.revision then right.revision=right.revision+1 end
            end
            if correction<0 then correction=-correction end
            if correction>residual then residual=correction end
        elseif segmentVisits then
            -- Retire swept edge witnesses at the original visit boundary.
            if edge[7] and left.revision then left.revision=left.revision+1 end
            if edge[8] and right.revision then right.revision=right.revision+1 end
        end
    end
    return residual
end

-- Unit tangent and width axes without temporary vector tables.
local function axis(x,y,z,fx,fy,fz)
    local length=sqrt(x*x+y*y+z*z)
    if length>1e-7 then
        local inv=1/length
        return x*inv,y*inv,z*inv
    end
    return fx,fy,fz
end

local function stripAxes(a,b,c,d,fx,fy,fz)
    local x,y,z=axis(b[1]-a[1],b[2]-a[2],b[3]-a[3],fx,fy,fz)
    local u=(c[1]-a[1])+(d[1]-b[1])
    local v=(c[2]-a[2])+(d[2]-b[2])
    local w=(c[3]-a[3])+(d[3]-b[3])
    local projection=u*x+v*y+w*z
    return x,y,z,axis(u-x*projection,v-y*projection,w-z*projection)
end

local function hasSpan(a,b)
    local x,y,z=a[1]-b[1],a[2]-b[2],a[3]-b[3]
    return x*x+y*y+z*z>1e-14
end

-- A vanishing transverse axis leaves the twist undefined only for this
-- joint. Use its ordinary swing, retaining every other published row.
local function publishStripSwing(p,row,poses,out)
    local a,b=row[1],row[2]
    local states=row.states
    local contact=not p.refits
    local frames=contact and (states.garmentFrames or states.branch) or poses
    local src=frames[row[5]]
    if row.tip and not row.swingRoot and not (contact and states.garmentFrames) then
        out[4],out[5],out[6],out[7]=src[4],src[5],src[6],src[7]
        return
    end
    local ax,ay,az
    if contact then
        -- Contact axes are stored on the child, including the incoming
        -- edge used by the tip of a guided chain.
        if row.tip then a,b=b,a end
        local f=b.animation or b
        ax,ay,az=f.ux,f.uy,f.uz
    else
        local target=poses[row[6]]
        ax,ay,az=direction(target[1]-src[1],target[2]-src[2],target[3]-src[3],0,0,1)
    end
    local x,y,z=direction(b[1]-a[1],b[2]-a[2],b[3]-a[3],ax,ay,az)
    local i,j,k,w=swing(ax,ay,az,x,y,z)
    multiply(out,i,j,k,w,src)
end

-- A provisional offset frame is valid only within its current fit, before
-- the next set of targets. A tiny final correction may leave some rows
-- unchanged and move others, including interpolated width samples.
local function sameStripRow(row,prior)
    for i=1,4 do
        local k=row[i]
        local j=i*3
        if prior[j-2]~=k[1] or prior[j-1]~=k[2] or prior[j]~=k[3] then return false end
    end
    return true
end

local function stripFrames(p,poses,over,publish,selection)
    local rows=selection or p.stripRows
    if not rows then return end
    if p.stripSamples then
        for _,k in ipairs(p.stripSamples) do samplePosition(k,k.a,k.b,k.t) end
    end
    local q=p.stripRotation
    if not q then q={0,0,0};p.stripRotation=q end
    local reusable=false
    local capture=selection and not p.compact
    local reuse=p.provisional and not selection
    for n=1,#rows do
        local row=rows[n]
        local src=poses[row[5]]
        -- The tip reverses both tangents of the previous frame. Swing
        -- and signed twist give the same rotation unless a direction
        -- collapses, is antiparallel or is on the atan2 branch cut.
        local prior=row.provisional
        if capture and prior then prior.valid=false end
        if reuse and prior and prior.valid and sameStripRow(row,prior) then
            local out,point=over[row[5]],row[1]
            if publish then out[1],out[2],out[3]=point[1],point[2],point[3] end
            out[4],out[5],out[6],out[7]=prior.i,prior.j,prior.k,prior.w
            q[4],q[5],q[6],q[7]=prior.x,prior.y,prior.z,prior.r
            reusable=prior.reversible
        elseif row.reverse and reusable and not selection and
            hasSpan(src,poses[row[6]]) and hasSpan(row[1],row[2]) then
            local out=over[row[5]]
            if publish then
                local point=row[1]
                out[1],out[2],out[3]=point[1],point[2],point[3]
            end
            multiply(out,q[4],q[5],q[6],q[7],src)
            reusable=false
        else
            local rx,ry,rz,ux,uy,uz
            if row.tx then
                rx,ry,rz,ux,uy,uz=row.tx,row.ty,row.tz,row.wx,row.wy,row.wz
            else
                local a=row[3].samplePose or poses[row[7]]
                local b=row[4].samplePose or poses[row[8]]
                rx,ry,rz,ux,uy,uz=stripAxes(src,poses[row[6]],a,b,0,1,0)
            end
            local sx,sy,sz,vx,vy,vz=stripAxes(row[1],row[2],row[3],row[4],rx,ry,rz)
            if publish then
                local out,point=over[row[5]],row[1]
                out[1],out[2],out[3]=point[1],point[2],point[3]
                if not (ux and vx) then publishStripSwing(p,row,poses,out) end
            end
            reusable=false
            if ux and vx then
                q[4],q[5],q[6],q[7]=swing(rx,ry,rz,sx,sy,sz)
                local x,y,z=rotate(q,ux,uy,uz)
                local twist=sx*(y*vz-z*vy)+sy*(z*vx-x*vz)+sz*(x*vy-y*vx)
                local cosine=x*vx+y*vy+z*vz
                local half=.5*math.atan2(twist,cosine)
                reusable=q[7]~=0 and (twist~=0 or cosine>0)
                local sine=math.sin(half)
                multiply(q,sx*sine,sy*sine,sz*sine,math.cos(half),q)
                local out=over[row[5]]
                multiply(out,q[4],q[5],q[6],q[7],src)
                if capture then
                    prior=prior or {}
                    row.provisional=prior
                    for i=1,4 do
                        local k=row[i]
                        local j=i*3
                        prior[j-2],prior[j-1],prior[j]=k[1],k[2],k[3]
                    end
                    prior.i,prior.j,prior.k,prior.w=out[4],out[5],out[6],out[7]
                    prior.x,prior.y,prior.z,prior.r=q[4],q[5],q[6],q[7]
                    prior.valid,prior.reversible=true,reusable
                end
            end
        end
    end
    if capture then p.provisional=true end
    return true
end

-- A dependency joins the entire connected component, including every
-- possible capsule target, even on a tick when the broad phase is empty.
-- Sharing a read-only animation root or a static collider is harmless.
local function linkComponents(p)
    local chains=p.def.chains
    local parent,owner,particle={},{},{}
    local function root(i)
        while parent[i]~=i do
            parent[i]=parent[parent[i]]
            i=parent[i]
        end
        return i
    end
    local function join(i,j)
        if i and j then parent[root(j)]=root(i) end
    end
    for i,ch in ipairs(chains) do
        parent[i]=i
        for n,j in ipairs(ch.j) do
            if p.chains then particle[p.chains[i][n]]=i end
            if n>1 or ch.root_swing then
                for _,node in ipairs(j[1]) do
                    join(i,owner[node])
                    owner[node]=i
                end
            end
        end
    end
    for i,ch in ipairs(chains) do
        join(i,owner[ch.attach])
        if not ch.root_swing then join(i,owner[ch.j[1][1][1]]) end
    end
    local links=p.def.links or {}
    for _,link in ipairs(links) do
        join(link[1],link[2])
        for _,cap in ipairs(link[6]) do
            for _,id in ipairs(cap[3]) do join(link[1],owner[id]) end
        end
    end
    local dynamic=p.def.dynamic or {}
    for _,entry in ipairs(dynamic) do
        local shape=p.def.cols[entry[1]]
        local a=owner[shape[1]]
        join(a,owner[shape[2]])
        for _,id in ipairs(entry[2]) do join(a,owner[id]) end
    end

    local groups,byRoot,byChain={},{},{}
    for i,ch in ipairs(chains) do
        local r=root(i)
        local group=byRoot[r]
        if not group then
            group={indices={},order={},chains={},links={},stripRows={}}
            byRoot[r]=group
            groups[#groups+1]=group
        end
        byChain[i]=group
        group.indices[#group.indices+1]=i
        group.order[#group.order+1]=ch
        if p.chains then group.chains[#group.chains+1]=p.chains[i] end
        if ch.attach or (not ch.root_swing and owner[ch.j[1][1][1]]) then group.nested=true end
    end
    for _,row in ipairs(p.links or {}) do
        local group=byChain[row.source[1]]
        group.links[#group.links+1]=row
        if #row.source[6]>0 then group.capsules=true end
    end
    for _,row in ipairs(p.stripRows or {}) do
        local group=byChain[particle[row[1]]]
        group.stripRows[#group.stripRows+1]=row
    end
    for _,k in ipairs(p.stripSamples or {}) do
        local group=byChain[particle[k.a]]
        group.stripSamples=group.stripSamples or {}
        group.stripSamples[#group.stripSamples+1]=k
    end
    for index,entry in ipairs(dynamic) do
        local group=byChain[owner[p.def.cols[entry[1]][1]]]
        group.bars=group.bars or {}
        group.bars[#group.bars+1]=index
    end
    return groups,byChain,owner
end

-- Split clocks only at a complete pose boundary. The constraint graph
-- already includes attachments, shared particles and capsule targets. Add
-- the hierarchy, driver and animated collider reads before assigning any
-- history. Two readers of the same external animation stay independent.
local function poseViews(def,split,ordinary,unit)
    local _,byChain,owner=linkComponents({def=def})
    local function root(a)
        while a and a.parent do
            a.parent=a.parent.parent or a.parent
            a=a.parent
        end
        return a
    end
    local function join(a,b)
        a,b=root(a),root(b)
        if a and b and a~=b then b.parent=a end
    end
    local nodes,rules,reads={},{},{}
    local function read(group,id)
        if nodes[id] then
            join(group,nodes[id])
        else
            local list=reads[group] or {}
            list[id]=true
            reads[group]=list
        end
    end
    for _,b in ipairs(def.localBones) do nodes[b[1]]={} end
    for id,index in pairs(owner) do
        if split and not nodes[id] then return end
        join(byChain[index],nodes[id])
        nodes[id]=byChain[index]
    end
    for i,rule in ipairs(def.rules) do
        local target=nodes[rule.target] or {}
        rules[i]=target
        for _,pair in ipairs(rule.inputs) do
            read(target,pair[1])
            read(target,pair[2])
        end
    end
    for _,b in ipairs(def.localBones) do
        read(nodes[b[1]],b[2])
        join(nodes[b[1]],rules[b[5]])
    end
    local function mount(group,index)
        local c=def.cols[index]
        read(group,c[1])
        read(group,c[2])
    end
    for i,ch in ipairs(def.chains) do
        local group=byChain[i]
        for _,j in ipairs(ch.j) do
            read(group,j[1][1])
            for _,index in ipairs(j[7]) do mount(group,index) end
        end
    end
    for _,entry in ipairs(def.dynamic or {}) do
        local group=nodes[def.cols[entry[1]][1]]
        if entry[4] then read(group,entry[4][1]) end
        for _,index in ipairs(entry[3] or {}) do mount(group,index) end
    end
    -- A native intermediate may hide a dependency on a posed bone. Resolve
    -- it once at V2 binding, before partitioning drops the other view's rules.
    if unit and #def.rules>0 and U.scene_graph_parent then
        local parents,visited={},{}
        for group,list in pairs(reads) do
            for id in pairs(list) do
                local n=id
                while n>0 and not nodes[n] and visited[n]~=group do
                    visited[n]=group
                    if parents[n]==nil then
                        local ok,parent=pcall(U.scene_graph_parent,unit,n)
                        if not ok or type(parent)~="number" or parent<1 or parent>def.count
                            or parent~=math.floor(parent) then parent=0 end
                        parents[n]=parent
                    end
                    n=parents[n]
                end
                if nodes[n] then join(group,nodes[n]) end
            end
        end
    end
    -- Use the same dependencies for the initial ordinary/contact split
    -- and for the per-component clocks inside the contact solver.
    local free,swept,views={},{},{}
    for _,link in ipairs(def.links or {}) do root(byChain[link[1]]).linked=true end
    for _,entry in ipairs(def.dynamic or {}) do
        root(nodes[def.cols[entry[1]][1]]).dynamic=true
    end
    if split then
        for i,ch in ipairs(def.chains) do
            if (ch.segment_count or 0)>0 then root(byChain[i]).swept=true end
        end
        for _,i in ipairs(def.tailRecovery or {}) do
            local group=root(byChain[i])
            if group and group.dynamic and not group.linked then group.swept=true end
        end
        for _,entry in ipairs(def.dynamic or {}) do
            local shape=def.cols[entry[1]]
            if M.sweptBar(entry,shape) then root(nodes[shape[1]]).swept=true end
        end
        local count=0
        for _,group in ipairs(byChain) do
            if root(group).swept then count=count+1 end
        end
        if count==0 or count==#byChain then return end
    else
        -- A batch of free chains can share a reset only when it reads
        -- the same animated root. A multi-root dependency owns its clock.
        local parents={}
        if ordinary then
            for _,b in ipairs(def.localBones) do
                if not b[5] and not b[7] then parents[b[1]]=parents[b[2]] or b[2] end
            end
        end
        for i,ch in ipairs(def.chains) do
            local group=root(byChain[i])
            local id=ch.j[1][1][1]
            if not ordinary then
                for _,joint in ipairs(ch.j) do
                    if #joint[7]>0 then group.masked=true;break end
                end
            end
            if ordinary and ch.root_swing then id=parents[id] or id end
            if group.anchor and group.anchor~=id then group.multiRoot=true end
            group.anchor=id
        end
    end
    local function view(group)
        local key=root(group)
        if split then key=key.swept and swept or free
        -- Ordinary components share only the root sample and clock. Their
        -- independent plans live in bindParts. A swept leg can veto tick
        -- borrowing, so keep that guard private to its contact component.
        elseif not key.multiRoot and (ordinary or not (key.linked or key.dynamic or key.masked)) then
            if key.anchor then
                free[key.anchor]=free[key.anchor] or {}
                key=free[key.anchor]
            else
                key=free
            end
        end
        if not key.view then
            key.view={count=def.count,chains={},localBones={},rules={},sources={},cols=def.cols,guards=def.guards,
                      fixed_dt=def.fixed_dt,poseVersion=def.poseVersion,contactSubset=not split,
                      sharedCols=def.sharedCols}
            views[#views+1]=key.view
        end
        return key.view
    end
    local function copy(row)
        local out={}
        for k,v in pairs(row) do out[k]=v end
        return out
    end
    local function append(part,name,value)
        local list=part[name] or {}
        list[#list+1]=value
        part[name]=list
        return #list
    end
    local index,ruleIndex={},{}
    for i,ch in ipairs(def.chains) do
        local part=view(byChain[i])
        index[i]=append(part,"chains",ch)
        if (ch.segment_count or 0)>0 then part.contactSolver=true end
        if byChain[i].nested then part.nested=true end
    end
    for _,i in ipairs(def.poseChainOrder or {}) do append(view(byChain[i]),"poseChainOrder",index[i]) end
    for _,i in ipairs(def.tailRecovery or {}) do
        local group=root(byChain[i])
        if group and group.dynamic and not group.linked then
            append(view(group),"tailRecovery",index[i])
        end
    end
    for _,link in ipairs(def.links or {}) do
        local row=copy(link)
        row[1],row[2]=index[link[1]],index[link[2]]
        append(view(byChain[link[1]]),"links",row)
    end
    for _,entry in ipairs(def.dynamic or {}) do
        append(view(nodes[def.cols[entry[1]][1]]),"dynamic",entry)
    end
    for i,rule in ipairs(def.rules) do ruleIndex[i]=append(view(rules[i]),"rules",rule) end
    for _,bone in ipairs(def.localBones) do
        local row=bone
        if bone[5] then
            row=copy(bone)
            row[5]=ruleIndex[bone[5]]
        end
        append(view(nodes[bone[1]]),"localBones",row)
    end
    if #views<2 then return end
    -- Preserve source order and never borrow a pruned, stale sample from
    -- a neighbouring view after its first-frame stream bindings change.
    for group,list in pairs(reads) do
        local required=view(group).sources
        for id in pairs(list) do required[id]=true end
    end
    for _,part in ipairs(views) do
        local required=part.sources
        part.sources={}
        for _,id in ipairs(def.sources) do
            if required[id] or (nodes[id] and view(nodes[id])==part) then
                part.sources[#part.sources+1]=id
            end
        end
    end
    if split then return free.view,swept.view end
    return views
end

local function capsuleContacts(p,a,b,radius,ownerA,ownerB,hits)
    local residual=0
    for _,node in ipairs(hits) do
        local particle=p.nodes[node]
        local sx,sy,sz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
        local k=particle.state
        local dx,dy,dz=k[1]-a[1],k[2]-a[2],k[3]-a[3]
        local n2=sx*sx+sy*sy+sz*sz
        local t=n2>1e-14 and clamp((dx*sx+dy*sy+dz*sz)/n2,0,1) or 0
        dx,dy,dz=dx-sx*t,dy-sy*t,dz-sz*t
        local distance=sqrt(dx*dx+dy*dy+dz*dz)
        local penetration=radius+particle.radius-distance
        if penetration>0 then
            local wa,wb=1-t,t
            if ownerA==ownerB then wa,wb=1,0 end
            if ownerA.pinned then wa=0 end
            if ownerB.pinned then wb=0 end
            local gradient=distance>1e-7 and scale({dx,dy,dz},1/distance) or orthogonal(unit({sx,sy,sz},{0,1,0}))
            local push=scale(gradient,penetration/(1+wa*wa+wb*wb))
            shift(particle.state,push,1);shift(ownerA,push,-wa);shift(ownerB,push,-wb)
            residual=max(residual,penetration)
        end
    end
    return residual
end
local function bindDynamic(p)
    p.dynamic={}
    local bodyMasks={}
    p.activeDynamic={}
    p.dynamicWatch={}
    p.dynamicOnly=not p.def.links and not p.def.nested
    for _,ch in ipairs(p.order) do
        if ch.attach then p.dynamicOnly=false end
    end
    p.fastBody=p.dynamicOnly
    p.dynamicPoints={}
    for _,states in ipairs(p.chains) do
        for index,k in ipairs(states) do
            if p.nodes[k.node] then
                k.dynamicIndex,k.dynamicChain=index,states
                p.dynamicPoints[#p.dynamicPoints+1]=k
            end
        end
    end
    for _,entry in ipairs(p.def.dynamic) do
        local c=p.def.cols[entry[1]]
        local bar={shape=c,ownerA=p.nodes[c[1]].state,ownerB=p.nodes[c[2]].state,
                   hits={},radii={},bodies=entry[3] or {},a={},b={},lastA={},lastB={},p=p,
                   nearby={},nearBodies={},bounds={},observed={},included={},setVersion=0}
        bar.facing=entry[4]
        -- Pick a broad phase per primitive, independently of strip gains and
        -- iteration limits. Short masks cost less to scan than to maintain a
        -- neighbourhood. A plane or an enclosing volume always needs all hits.
        -- Select particle and body masks separately. A long body list must
        -- not allocate watchers for a plane or a short list of particles.
        bar.scanHits=#entry[2]<=16 or c[10]==2 or c[11]
        bar.scanBodies=#bar.bodies<=3
        bar.scan=bar.scanHits and bar.scanBodies
        bar.outerMask=bar.scanHits and c[10]~=2 and not c[11]
        bar.offsetA=c[3]~=0 or c[4]~=0 or c[5]~=0
        bar.rotateA=bar.offsetA or c[10]==2
        bar.rotateB=c[10]==1 and (c[6]~=0 or c[7]~=0 or c[8]~=0)
        bar.atJoints=not (bar.rotateA or bar.rotateB)
        if not bar.atJoints then
            p.dynamicRotation=true
            local function requireFrame(owner)
                local chain=owner.dynamicChain
                owner.rotationReaders=(owner.rotationReaders or 0)+1
                chain.groupFrames=chain.groupFrames or {}
                chain.groupFrames[owner.dynamicIndex]=true
            end
            if bar.rotateA then requireFrame(bar.ownerA) end
            if bar.rotateB then requireFrame(bar.ownerB) end
        end
        if #entry[2]>0 then p.fastBody=false end
        -- Bars with identical ordered targets share the two sets of body
        -- bounds for this step. Shape buffers may swap at each new sample.
        local key=table.concat(bar.bodies,",")
        local mask=bodyMasks[key]
        if not mask then
            mask={terminal={},swept={}}
            bodyMasks[key]=mask
        end
        bar.bodyMask=mask
        bar.bodyBox,bar.localBodies={},{}
        if c[11] and c[10]==0 and bar.ownerA==bar.ownerB and not bar.ownerA.pinned and
           (p.dynamicOnly or p.def.links and #entry[2]==1 and #bar.bodies==0 and bar.ownerA.dynamicIndex>1) then
            bar.containment={}
        end
        for _,node in ipairs(entry[2]) do
            local point=p.nodes[node]
            bar.hits[#bar.hits+1]=point
            bar.radii[#bar.hits]=c[11] and max(0,c[9]-point.radius) or c[9]+point.radius
            if bar.containment and not point.state.pinned and point.state.dynamicChain~=bar.ownerA.dynamicChain then
                bar.containment[#bar.hits]={}
            end
            if bar.scanHits then
                bar.nearby[#bar.hits]=#bar.hits
            else
                local k=point.state
                if not k.watch then
                    k.watch={}
                    p.dynamicWatch[#p.dynamicWatch+1]=k
                end
                k.watch[#k.watch+1]=bar
            end
        end
        bar.isolatedSphere=bar.containment and bar.containment[1] and #bar.hits==1 and
                           #bar.bodies==0 and not bar.atJoints
        bar.paired=#bar.hits==0 and #bar.bodies>1 and c[10]==1 and bar.atJoints and not bar.facing and
                   not bar.ownerA.pinned and not bar.ownerB.pinned and bar.ownerA.dynamicChain~=bar.ownerB.dynamicChain
        bar.witnesses={}
        for _,index in ipairs(bar.bodies) do
            bar.witnesses[index]={}
            if not p.cols[index] then
                p.colliders[#p.colliders+1]=index
                p.cols[index],p.oldCols[index],p.fat[index]={},{},{}
            end
        end
        if #bar.hits>0 or (#bar.bodies>0 and not (bar.ownerA.pinned and bar.ownerB.pinned)) then
            p.activeDynamic[#p.activeDynamic+1]=bar
        end
        p.dynamic[#p.dynamic+1]=bar
    end
end

local function dynamicEndpoints(bar,over,a,b)
    local c=bar.shape
    local ownerA,ownerB=bar.ownerA,bar.ownerB
    if bar.atJoints then
        if c[10]==0 then ownerB=ownerA end
        a[1],a[2],a[3]=ownerA[1],ownerA[2],ownerA[3]
        b[1],b[2],b[3]=ownerB[1],ownerB[2],ownerB[3]
        return
    end
    if bar.offsetA then
        local x,y,z=rotate(over[c[1]],c[3],c[4],c[5])
        a[1],a[2],a[3]=ownerA[1]+x,ownerA[2]+y,ownerA[3]+z
    else
        a[1],a[2],a[3]=ownerA[1],ownerA[2],ownerA[3]
    end
    if c[10]==0 then
        b[1],b[2],b[3]=a[1],a[2],a[3]
    elseif c[10]==1 then
        if bar.rotateB then
            local x,y,z=rotate(over[c[2]],c[6],c[7],c[8])
            b[1],b[2],b[3]=ownerB[1]+x,ownerB[2]+y,ownerB[3]+z
        else
            b[1],b[2],b[3]=ownerB[1],ownerB[2],ownerB[3]
        end
    else
        b[1],b[2],b[3]=rotate(over[c[1]],c[6],c[7],c[8])
    end
end

-- A nearby list is valid until an endpoint or an eligible particle leaves
-- its padded interval. Refit only the affected intervals; a particle moved
-- by an earlier bar can therefore enter a later bar's candidate list.
local function updateDynamicPoint(p,s)
    if not s.watch then return end
    local x,y,z=s[1],s[2],s[3]
    if s.bx and abs(x-s.bx)<=.015 and abs(y-s.by)<=.015 and abs(z-s.bz)<=.015 then return end
    s.bx,s.by,s.bz=x,y,z
    for _,bar in ipairs(s.watch) do
        local box=bar.bounds
        if box[1] and not bar.stale and bar.included[s]~=bar.setVersion then
            local margin=.015+s.r+bar.shape[9]
            if z>=box[3]-margin and z<=box[6]+margin and x>=box[1]-margin and x<=box[4]+margin and
                y>=box[2]-margin and y<=box[5]+margin then bar.stale=true end
        end
    end
end
local function dynamicNear(bar,sweep)
    local a,b,box,p=bar.a,bar.b,bar.bounds,bar.p
    -- A strip can revisit the same capsule many times while the endpoints
    -- remain in the padded interval. Only the first pass needs old endpoints.
    if not sweep and not bar.stale and bar.bodyGeneration==p.generation and box[1] and
        a[1]>=box[1] and a[1]<=box[4] and a[2]>=box[2] and a[2]<=box[5] and
        a[3]>=box[3] and a[3]<=box[6] and b[1]>=box[1] and b[1]<=box[4] and
        b[2]>=box[2] and b[2]<=box[5] and b[3]>=box[3] and b[3]<=box[6] then return end
    local lx,ly,lz=min(a[1],b[1]),min(a[2],b[2]),min(a[3],b[3])
    local hx,hy,hz=max(a[1],b[1]),max(a[2],b[2]),max(a[3],b[3])
    if sweep and bar.lastA[1] then
        a,b=bar.lastA,bar.lastB
        lx,ly,lz=min(lx,a[1],b[1]),min(ly,a[2],b[2]),min(lz,a[3],b[3])
        hx,hy,hz=max(hx,a[1],b[1]),max(hy,a[2],b[2]),max(hz,a[3],b[3])
    end
    local rebuild=not box[1] or lx<box[1] or ly<box[2] or lz<box[3] or
                    hx>box[4] or hy>box[5] or hz>box[6]
    if not rebuild and not bar.stale and bar.bodyGeneration==p.generation then return end
    if rebuild then
        box[1],box[2],box[3],box[4],box[5],box[6]=lx-.012,ly-.012,lz-.012,hx+.012,hy+.012,hz+.012
    end
    local r=bar.shape[9]
    lx,ly,lz=box[1]-r,box[2]-r,box[3]-r
    hx,hy,hz=box[4]+r,box[5]+r,box[6]+r
    if not bar.scanHits and (rebuild or bar.stale) then
        bar.stale=nil
        bar.setVersion=bar.setVersion+1
        local near=bar.nearby
        local count=0
        for i,point in ipairs(bar.hits) do
            local k,margin=point.state,point.radius+.015
            if k.bz>=lz-margin and k.bz<=hz+margin and k.bx>=lx-margin and k.bx<=hx+margin and
               k.by>=ly-margin and k.by<=hy+margin then
                count=count+1;near[count]=i;bar.included[k]=bar.setVersion
            end
        end
        for i=count+1,#near do near[i]=nil end
    end
    if bar.scanBodies then
        bar.bodyGeneration=p.generation
    elseif rebuild or bar.bodyGeneration~=p.generation then
        bar.bodyGeneration=p.generation
        local near=bar.nearBodies
        local count=0
        for i,id in ipairs(bar.bodies) do
            local fat=p.fat[id]
            if not fat[1] or fat[3]<=hz and fat[6]>=lz and fat[1]<=hx and fat[4]>=lx and fat[2]<=hy and fat[5]>=ly then
                count=count+1;near[count]=i
            end
        end
        for i=count+1,#near do near[i]=nil end
    end
end
local function translateNode(s,x,y,z,p)
    s[1],s[2],s[3]=s[1]+x,s[2]+y,s[3]+z
    s.revision=s.revision+1
    local chain=s.dynamicChain
    if chain.tailSite and s.dynamicIndex>=#chain-2 and p.tailClock and x*x+y*y+z*z>1e-14 then
        chain.lastTailContact=p.tailClock
        chain.tailSite.fade=1
    end
    chain.dynamicDirty=min(chain.dynamicDirty or s.dynamicIndex,s.dynamicIndex)
    if s.watch and not p.projectingStrips then updateDynamicPoint(p,s) end
end

-- For an endpoint at a bone origin, intersect the contact plane with its
-- sphere of reach. A pure Cartesian correction can otherwise be cancelled
-- by the same length projection on every iteration.
-- Spend any missing normal reach at the preceding joint. Translating its
-- descendants preserves their relative pose before the ordinary refit.
local function extendReach(bar,chain,index,nx,ny,nz,depth)
    if depth<=1e-7 or index<2 then return end
    local s,parent=chain[index],chain[index-1]
    local length=(s.animation or s).length
    local height=(s[1]-parent[1])*nx+(s[2]-parent[2])*ny+(s[3]-parent[3])*nz
    local missing=height+depth-length
    if missing>1e-7 then extendReach(bar,chain,index-1,nx,ny,nz,missing) end
    local x,y,z=s[1],s[2],s[3]
    pushEdge(parent,s,1,nx,ny,nz,min(depth,length),false)
    local dx,dy,dz=s[1]-x,s[2]-y,s[3]-z
    s[1],s[2],s[3]=x,y,z
    for i=index,#chain do translateNode(chain[i],dx,dy,dz,bar.p) end
end

local function moveOwner(bar,s,endPoint,weight,nx,ny,nz,amount,arc)
    if weight<=0 then return 0 end
    local x,y,z=s[1],s[2],s[3]
    if arc and s.dynamicIndex>1 then
        local parent=s.dynamicChain[s.dynamicIndex-1]
        if bar.p.dynamicOnly and bar.atJoints and bar.ownerA.dynamicChain~=bar.ownerB.dynamicChain then
            local height=(s[1]-parent[1])*nx+(s[2]-parent[2])*ny+(s[3]-parent[3])*nz
            local missing=height+weight*amount-(s.animation or s).length
            if missing>1e-7 and s.dynamicIndex>2 then
                extendReach(bar,s.dynamicChain,s.dynamicIndex-1,nx,ny,nz,missing)
                local gain=(s[1]-x)*nx+(s[2]-y)*ny+(s[3]-z)*nz
                amount=max(0,amount-gain/weight)
            end
        end
        -- Preserve a fraction of the downstream displacement from this local
        -- cross-chain correction. extendReach has already carried its own translation.
        local chain=s.dynamicChain
        local follow=chain.dynamicFollow
        if follow and follow>0 and s.dynamicIndex<#chain and bar.ownerA.dynamicChain~=bar.ownerB.dynamicChain then
            local px,py,pz=s[1],s[2],s[3]
            pushEdge(parent,s,1,nx,ny,nz,weight*amount,false)
            local dx,dy,dz=(s[1]-px)*follow,(s[2]-py)*follow,(s[3]-pz)*follow
            if dx~=0 or dy~=0 or dz~=0 then
                for child=s.dynamicIndex+1,#chain do
                    translateNode(chain[child],dx,dy,dz,bar.p)
                end
            end
        else
            pushEdge(parent,s,1,nx,ny,nz,weight*amount,false)
        end
        local dx,dy,dz=s[1]-x,s[2]-y,s[3]-z
        s[1],s[2],s[3]=x,y,z
        translateNode(s,dx,dy,dz,bar.p)
        endPoint[1],endPoint[2],endPoint[3]=endPoint[1]+dx,endPoint[2]+dy,endPoint[3]+dz
        return max(0,dx*nx+dy*ny+dz*nz)*weight
    end
    local delta=weight*amount
    local dx,dy,dz=delta*nx,delta*ny,delta*nz
    translateNode(s,dx,dy,dz,bar.p)
    endPoint[1],endPoint[2],endPoint[3]=endPoint[1]+dx,endPoint[2]+dy,endPoint[3]+dz
    return delta*weight
end

-- Fit the receiver to the intersection of its sphere of reach and the
-- contact plane now. Its length refit would otherwise undo normal motion
-- and require another visit to the bridge. Roots have no incoming edge.
local function pushReceiver(bar,s,nx,ny,nz,amount,fitPair)
    if (bar.relaxBridge or fitPair) and s.dynamicIndex>1 and (s.animation or s).length then
        local x,y,z=s[1],s[2],s[3]
        pushEdge(s.dynamicChain[s.dynamicIndex-1],s,1,nx,ny,nz,amount,false)
        local dx,dy,dz=s[1]-x,s[2]-y,s[3]-z
        s[1],s[2],s[3]=x,y,z
        translateNode(s,dx,dy,dz,bar.p)
    else
        translateNode(s,nx*amount,ny*amount,nz*amount,bar.p)
    end
end

-- The segment Jacobian distributes the correction by the actual contact
-- parameter. A capsule rigidly attached to one joint has just one owner.
local function pushDynamic(bar,t,nx,ny,nz,depth,target,fitPair)
    if depth<=1e-7 then return 0 end
    local a,b=bar.a,bar.b
    local first,second=bar.ownerA,bar.ownerB
    local wa,wb=1-t,t
    if first==second then wa,wb=1,0 end
    if first.pinned then wa=0 end
    if second.pinned then wb=0 end
    local mass=wa*wa+wb*wb+(target and 1 or 0)
    if mass<1e-10 then return 0 end
    local amount=depth/mass
    if not target then
        -- Reprojection onto fixed-length strips takes back part of the
        -- displacement. Limit the extra body response to two millimetres.
        if bar.p.projectingStrips and not bar.p.dynamicOnly then amount=amount+min(.002,.25*amount) end
        -- A contact close to a pinned endpoint has little leverage.
        if wa>0 then amount=min(amount,(first.animation or first).length/wa) end
        if wb>0 then amount=min(amount,(second.animation or second).length/wb) end
    end
    if target then pushReceiver(bar,target,-nx,-ny,-nz,amount,fitPair) end
    local arc=fitPair or not target and (bar.p.dynamicOnly or bar.relaxBridge or bar.paired)
    local beforeX,beforeY,beforeZ=a[1],a[2],a[3]
    local applied=moveOwner(bar,first,a,wa,nx,ny,nz,amount,arc)
    if first==second then
        if bar.shape[10]~=2 then
            b[1],b[2],b[3]=b[1]+a[1]-beforeX,b[2]+a[2]-beforeY,b[3]+a[3]-beforeZ
        end
    else
        applied=applied+moveOwner(bar,second,b,wb,nx,ny,nz,amount,arc)
    end
    return applied+(target and amount or 0)
end

-- A plane has a single translational owner. Its normal is constant during
-- projection, while each hit immediately moves the origin for the next one.
-- Apply the unit-mass Jacobian directly, retaining all dirty-chain tracking.
local function planeParticles(bar)
    local a,b=bar.a,bar.b
    local ax,ay,az=a[1],a[2],a[3]
    local nx,ny,nz=b[1],b[2],b[3]
    local owner=bar.ownerA
    local movable=not owner.pinned
    local share=movable and .5 or 1
    local peak=0
    local hits=bar.hits
    local previous=bar.activePlane
    bar.activePlane=nil
    for i=1,#hits do
        local point=hits[i]
        local s=point.state
        local gap=(s[1]-ax)*nx+(s[2]-ay)*ny+(s[3]-az)*nz-point.radius
        if gap< -1e-7 then
            local amount=-gap*share
            if bar.relaxBridge and movable then
                amount=amount+min(.004,.56*amount)
            elseif movable and bar.p.live and bar.p.def.links and #hits==1 and
                   owner.rotationReaders==1 and #bar.bodies==0 then
                -- Strip twist can swing the plane back into its receiver.
                -- Reserve clearance only for a repeated hit on this step.
                if previous then amount=amount+min(.012,2*point.radius,.25*amount) end
                bar.activePlane=point
            elseif movable and bar.p.dynamicOnly and bar.p.terminalProjection then
                -- Only the residual after restoring both lengths needs help.
                amount=amount+min(.004,.5*amount)
            end
            pushReceiver(bar,s,nx,ny,nz,amount)
            if movable then
                moveOwner(bar,owner,a,1,-nx,-ny,-nz,amount,bar.relaxBridge)
                ax,ay,az=a[1],a[2],a[3]
            end
            if -gap>peak then peak=-gap end
        end
    end
    return peak
end

local function predictShift(s,x,y,z,amount)
    local root=s.dynamicChain[s.dynamicIndex-1]
    local f=s.animation or s
    local dx,dy,dz=direction(s[1]+amount*x-root[1],s[2]+amount*y-root[2],s[3]+amount*z-root[3],f.ux,f.uy,f.uz)
    return root[1]+f.length*dx,root[2]+f.length*dy,root[3]+f.length*dz
end

-- The movable receiver must lie on its bone-length sphere. If the offset
-- cannot reach it even after rotation, intersect that sphere with the
-- offset radius around the predicted owner. Keep the nearest azimuth.
local function reachOffset(bar,s,ox,oy,oz,tx,ty,tz,radius,maxShift)
    local c=bar.shape
    local arm=sqrt(c[3]*c[3]+c[4]*c[4]+c[5]*c[5])
    local dx,dy,dz=tx-ox,ty-oy,tz-oz
    local gap=sqrt(dx*dx+dy*dy+dz*dz)-arm
    if abs(gap)<=radius or arm<1e-4 then return tx,ty,tz end
    local base=s.dynamicChain[s.dynamicIndex-1]
    local ax,ay,az=ox-base[1],oy-base[2],oz-base[3]
    local d=sqrt(ax*ax+ay*ay+az*az)
    if d<1e-7 then return tx,ty,tz end
    ax,ay,az=ax/d,ay/d,az/d
    local x,y,z=tx-base[1],ty-base[2],tz-base[3]
    local dot=x*ax+y*ay+z*az
    local ux,uy,uz=direction(x-dot*ax,y-dot*ay,z-dot*az)
    if not ux then return tx,ty,tz end
    local length=(s.animation or s).length
    local reach=clamp((length*length+d*d-arm*arm)/(2*d),-length,length)
    local side=sqrt(max(0,length*length-reach*reach))
    dx,dy,dz=reach*ax+side*ux-x,reach*ay+side*uy-y,reach*az+side*uz-z
    if dx*dx+dy*dy+dz*dz>maxShift*maxShift then return tx,ty,tz end
    translateNode(s,dx,dy,dz,bar.p)
    return tx+dx,ty+dy,tz+dz
end

-- A translated offset sphere can lose reach as its owner swings back to
-- bone length. Linearize the remaining rotation around that owner's joint.
local function aimOffset(bar,target,x,y,z,da,db,radius)
    local owner=bar.ownerA
    local child=owner.dynamicChain[owner.dynamicIndex+1]
    if not child then return end
    local ox,oy,oz=predictShift(owner,x,y,z,da)
    local tx,ty,tz=predictShift(target,x,y,z,-db)
    if bar.isolatedSphere and owner.rotationReaders==1 and db>da then
        tx,ty,tz=reachOffset(bar,target,ox,oy,oz,tx,ty,tz,radius,db)
    end
    local p,q,r=direction(child[1]-owner[1],child[2]-owner[2],child[3]-owner[3])
    local wx,wy,wz=child[1]-ox,child[2]-oy,child[3]-oz
    local i,j,k=direction(wx,wy,wz)
    if not p or not i or p*i+q*j+r*k<=0 then return end
    local qx,qy,qz,qw=swing(p,q,r,i,j,k)
    local a=bar.a
    local ux,uy,uz=rotateBy(qx,qy,qz,qw,a[1]-owner[1],a[2]-owner[2],a[3]-owner[3])
    local ex,ey,ez=tx-ox-ux,ty-oy-uy,tz-oz-uz
    local error=sqrt(ex*ex+ey*ey+ez*ez)
    local lever=ux*ux+uy*uy+uz*uz
    if error<=radius or lever<=1e-8 then return end
    -- Change the outgoing direction by (lever x error) x direction.
    -- Limit the correction when the lever is short or the hit is deep.
    local scale=(1-radius/error)/lever
    local dw=scale*(wx*ux+wy*uy+wz*uz)
    local du=scale*(wx*ex+wy*ey+wz*ez)
    local dx,dy,dz=dw*ex-du*ux,dw*ey-du*uy,dw*ez-du*uz
    local limit=.25*(child.animation or child).length
    local delta=sqrt(dx*dx+dy*dy+dz*dz)
    if delta>limit then
        local f=limit/delta
        dx,dy,dz=dx*f,dy*f,dz*f
    end
    if delta>1e-7 then translateNode(child,dx,dy,dz,bar.p) end
end

-- Measure which side actually moved after the first length/contact fit.
-- Transfer the residual to the less constrained side on the terminal visit.
local function containedPoint(bar,index,target,t,x,y,z,depth,radius)
    local h=bar.containment[index]
    local a,b=bar.a,bar.b
    if depth<=1e-7 then return 0 end
    local px,py,pz=a[1],a[2],a[3]
    if not bar.p.dynamicOnly then
        -- A strip can pull the receiver out again as it regains width.
        -- Keep the first sweep unchanged. On a repeated hit use both arcs
        -- and spend at most the available inner clearance on overtravel.
        if bar.isolatedSphere and bar.p.live and target.dynamicIndex>1 and bar.ownerA.rotationReaders==1 then
            if bar.activeInside then
                depth=depth+min(radius,.5*depth)
                if depth>1e-4 then aimOffset(bar,target,x,y,z,.5*depth,.5*depth,radius) end
                return pushDynamic(bar,t,x,y,z,depth,target,true)
            end
            bar.activeInside=true
        end
        return pushDynamic(bar,t,x,y,z,depth,target)
    elseif bar.p.groupPass==1 then
        h.cycle=bar.p.dynamicCycle
        h.px,h.py,h.pz=px,py,pz
        h.tx,h.ty,h.tz=target[1],target[2],target[3]
        h.x,h.y,h.z=x,y,z
        h.amount=depth*.5
    elseif bar.p.groupPass==2 and h.cycle==bar.p.dynamicCycle and h.amount>1e-7 and x*h.x+y*h.y+z*h.z>.5 then
        local u=clamp(((px-h.px)*h.x+(py-h.py)*h.y+(pz-h.pz)*h.z)/h.amount,0,1)
        local v=clamp(((h.tx-target[1])*h.x+(h.ty-target[2])*h.y+(h.tz-target[3])*h.z)/h.amount,0,1)
        local mass=u*u+v*v
        if mass>.01 then
            -- A small positive clearance alone can be too tight a bound for
            -- a fast squeeze. Limit extra travel by the shorter bone as well.
            local owner=bar.ownerA
            local reach=min((owner.animation or owner).length,(target.animation or target).length)
            local allowance=radius>0 and max(radius,min(.4*depth,.25*reach)) or 0
            local da=min(depth+allowance,depth*u/mass)
            local db=min(depth+allowance,depth*v/mass)
            if not bar.atJoints and depth>1e-4 then aimOffset(bar,target,x,y,z,da,db,radius) end
            translateNode(target,-x*db,-y*db,-z*db,bar.p)
            translateNode(bar.ownerA,x*da,y*da,z*da,bar.p)
            a[1],a[2],a[3]=px+x*da,py+y*da,pz+z*da
            b[1],b[2],b[3]=a[1],a[2],a[3]
            return da+db
        end
    end
    if bar.isolatedSphere and bar.ownerA.rotationReaders==1 and bar.p.terminalProjection and depth>1e-4 then
        -- A blocked pair can have no measurable translational mobility.
        -- Its offset can still gain reach through the outgoing edge.
        aimOffset(bar,target,x,y,z,.5*depth,.5*depth,radius)
    end
    return pushDynamic(bar,t,x,y,z,depth,target)
end

-- A short outward mask needs only the clamped segment distance. Use the
-- same flat particle loop for single mounts, true offsets and strip bars.
-- The strip impulse law is separate from the geometric candidate test.
local function projectOuterParticles(bar,p,strip,sweep)
    local a,b=bar.a,bar.b
    local peak=0
    local dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
    local l2=dx*dx+dy*dy+dz*dz
    local hits,radii=bar.hits,bar.radii
    for i=1,#hits do
        local s=hits[i].state
        local radius=radii[i]
        -- A clamped segment cannot enter a sphere if its ends
        -- are both outside the same face of its bounding cube.
        local x,y,z=s[1]-a[1],s[2]-a[2],s[3]-a[3]
        if (z<radius or z-dz<radius) and (z> -radius or z-dz> -radius)
            and (x<radius or x-dx<radius) and (x> -radius or x-dx> -radius)
            and (y<radius or y-dy<radius) and (y> -radius or y-dy> -radius) then
            local t=l2>1e-14 and (x*dx+y*dy+z*dz)/l2 or 0
            if t>1 then t=1 elseif t<0 then t=0 end
            x,y,z=x-t*dx,y-t*dy,z-t*dz
            local d2=x*x+y*y+z*z
            if d2<radius*radius then
                local distance=sqrt(d2)
                if distance>1e-9 then
                    x,y,z=x/distance,y/distance,z/distance
                else
                    local normal=orthogonal(unit({dx,dy,dz},{0,1,0}))
                    x,y,z=normal[1],normal[2],normal[3]
                end
                -- Some separation is lost when both chains regain their
                -- lengths. Bound the extra impulse on deep contacts.
                local depth=radius-distance
                if bar.relaxBridge then
                    depth=depth+min(bar.shape[9],.95*depth)
                elseif strip and not p.dynamicOnly then
                    depth=depth+min(.005,.4*depth)
                elseif strip and not sweep then
                    -- Repeat hits lose part of the separation during
                    -- length fitting. Limit the extra displacement on
                    -- the fixed clock, which seeds the next prediction.
                    if p.display then depth=depth+min(.0015,.65*depth)
                    else depth=depth+min(.0008,.2*depth) end
                end
                local delta=pushDynamic(bar,t,-x,-y,-z,depth,s)
                if delta>peak then peak=delta end
                dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
                l2=dx*dx+dy*dy+dz*dz
            end
        end
    end
    return peak
end

local function dynamicParticles(bar)
    if bar.outerMask then return projectOuterParticles(bar,bar.p) end
    if bar.shape[10]==2 then return planeParticles(bar) end
    local c,a,b=bar.shape,bar.a,bar.b
    local worst=0
    local hits,radii=bar.hits,bar.radii
    local near=bar.nearby
    local cursor,index=1,1
    if bar.scanHits then near=nil end
    local dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
    local l2=dx*dx+dy*dy+dz*dz
    local inside=c[11]
    while index<=#hits do
        if near then
            index=near[cursor]
            if not index then break end
            cursor=cursor+1
        end
        local particle=hits[index]
        local s=particle.state
        local x,y,z=s[1]-a[1],s[2]-a[2],s[3]-a[3]
        local radius=radii[index]
        if inside or (z<radius or z-dz<radius) and (z> -radius or z-dz> -radius)
            and (x<radius or x-dx<radius) and (x> -radius or x-dx> -radius)
            and (y<radius or y-dy<radius) and (y> -radius or y-dy> -radius) then
            local t=l2>1e-14 and (x*dx+y*dy+z*dz)/l2 or 0
            if t>1 then t=1 elseif t<0 then t=0 end
            x,y,z=x-t*dx,y-t*dy,z-t*dz
            local d2=x*x+y*y+z*z
            if (inside and d2>radius*radius) or (not inside and d2<radius*radius) then
                local distance=sqrt(d2)
                if distance>1e-9 then x,y,z=x/distance,y/distance,z/distance
                else
                    local normal=orthogonal(unit({dx,dy,dz},{0,1,0}))
                    x,y,z=normal[1],normal[2],normal[3]
                end
                local sign=inside and 1 or -1
                local depth=sign*(distance-radius)
                if bar.containment and bar.containment[index] and not bar.relaxBridge then
                    worst=max(worst,containedPoint(bar,index,s,t,x,y,z,depth,radius))
                else
                    if bar.relaxBridge and not inside then
                        depth=depth+min(c[9],.95*depth)
                    end
                    worst=max(worst,pushDynamic(bar,t,sign*x,sign*y,sign*z,depth,s))
                end
                dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
                l2=dx*dx+dy*dy+dz*dz
            end
        end
        -- Finish this bar in authored order after the first correction.
        -- Its moving endpoints can now reach a previously excluded particle.
        if worst>0 then near=nil end
        index=index+1
    end
    return worst
end

local function pushDynamicBody(bar,col,t,x,y,z,depth)
    local f=bar.facing
    if f and depth>1e-7 then
        local profile=bar.p
        local frame=profile.previousPose[f[1]]
        local ax,ay,az=rotate(frame,f[2],f[3],f[4])
        local dp=x*ax+y*ay+z*az
        if dp<f[5] then
            -- Follow the material's authored outward half-space. Measure the
            -- distance along that direction to the expanded capsule surface.
            -- The iterative solve refreshes the closest body/rod parameters.
            local radius=bar.shape[9]+col[8]
            local dist=math.max(0,radius-depth)
            local span=dist*dp
            depth=math.sqrt(math.max(0,radius*radius-dist*dist+span*span))-span
            x,y,z=ax,ay,az
        end
    end
    if bar.paired and (not bar.p.dynamicOnly or bar.p.terminalProjection) and depth>1e-7 then
        -- A corrected endpoint can move back into the first body while
        -- rotating away from the second one. Leave a small clearance only
        -- on measured second-pass residuals, never on the incoming sweep.
        if bar.p.fastBody and bar.p.groupPass==2 then
            depth=depth+min(.002,.05*bar.shape[9],depth)
        end
        -- An opposing contact on a different part of the rod can undo the
        -- preceding one. Solve for two endpoint shifts along this normal:
        -- zero displacement at the old contact, depth at the new contact.
        local previous=bar.lastT
        local opposing=previous and x*bar.lastX+y*bar.lastY+z*bar.lastZ<-.5
        bar.lastT,bar.lastX,bar.lastY,bar.lastZ=t,x,y,z
        if opposing and abs(t-previous)>.25 then
            local a,b=bar.ownerA,bar.ownerB
            local delta=depth/(t-previous)
            local sign=delta>0 and 1 or -1
            local da,db=abs(delta)*previous,abs(delta)*(1-previous)
            -- Keep the ordinary bounded projection for poor leverage.
            if da<=(a.animation or a).length and db<=(b.animation or b).length then
                x,y,z=x*sign,y*sign,z*sign
                local first=moveOwner(bar,a,bar.a,1,-x,-y,-z,da,true)
                local last=moveOwner(bar,b,bar.b,1,x,y,z,db,true)
                return max(first,last)
            end
        end
    end
    return pushDynamic(bar,t,x,y,z,depth)
end

local function dynamicBody(bar,col,old,sweep,witness)
    local a,b,r=bar.a,bar.b,bar.shape[9]
    if col[9]==2 or col.inside then
        -- Containment in a convex volume and a one-sided plane are extremal
        -- at an endpoint, including the radius of the moving capsule.
        local worst=0
        for i=0,(bar.shape[10]==0 and 0 or 1) do
            local v=i==0 and a or b
            local nx,ny,nz,depth
            if col[9]==2 then
                nx,ny,nz=col[4],col[5],col[6]
                depth=r-(v[1]-col[1])*nx-(v[2]-col[2])*ny-(v[3]-col[3])*nz
            else
                local _,_,x,y,z,gap=Contacts.closest(v,v,col,r,r)
                nx,ny,nz,depth=-x,-y,-z,gap+2*r
            end
            if depth>0 then worst=max(worst,pushDynamic(bar,i,nx,ny,nz,depth)) end
        end
        return worst
    end
    if sweep and bar.lastA[1] and old[1] then
        witness.gap=nil
        if bar.relax then witness.contactCycle=bar.p.dynamicCycle end
        local t,v,x,y,z,clear=sweep(bar.lastA,bar.lastB,a,b,old,col,r,r,witness)
        if clear then return 0 end
        if t then
            local dx=a[1]+t*(b[1]-a[1])-col[1]-v*col[4]
            local dy=a[2]+t*(b[2]-a[2])-col[2]-v*col[5]
            local dz=a[3]+t*(b[3]-a[3])-col[3]-v*col[6]
            local applied=pushDynamicBody(bar,col,t,x,y,z,r+col[8]-dx*x-dy*y-dz*z)
            if applied>0 then return applied end
        elseif witness.gap then
            -- The swept query has already measured this exact terminal pose.
            local gap=witness.gap
            if gap<0 then return pushDynamicBody(bar,col,witness.s,witness.x,witness.y,witness.z,-gap) end
            return 0
        end
    elseif witness.sepX and Contacts.support(a,b,col,r,r,witness.sepX,witness.sepY,witness.sepZ)>col.worldRoundoff+1e-7 then
        return 0
    end
    if not Contacts.near(a,b,col,r,r) then return 0 end
    local t,_,x,y,z,gap=Contacts.closest(a,b,col,r,r)
    if gap>col.contactPad then witness.sepX,witness.sepY,witness.sepZ=x,y,z end
    if gap>=0 then return 0 end
    local depth=-gap
    if bar.relax and bar.p.fastBody and bar.p.groupPass==2 and depth>1e-6 and depth<.001 then
        -- Reuse the first sweep's terminal measurement. Only extrapolate
        -- a shrinking residual at the same contact on the offset rod.
        local previous=witness.gap and -witness.gap
        if witness.contactCycle==bar.p.dynamicCycle and previous and depth<previous*.75 and
           x*witness.x+y*witness.y+z*witness.z>.9999 and abs(t-witness.s)<.01 then
            depth=depth+min(.00025,depth,depth*depth/(previous-depth))
        end
    end
    return pushDynamicBody(bar,col,t,x,y,z,depth)
end

-- A single receiver can constrain the final strip roll without moving a
-- joint. Resolve the plane already hit in this projection, or the existing
-- offset-sphere containment, while recording its frame for the next sweep.
local function twistContact(bar,over)
    local owner,a=bar.ownerA,bar.lastA
    local s=bar.hits[1].state
    local ux,uy,uz=a[1]-owner[1],a[2]-owner[2],a[3]-owner[3]
    local vx,vy,vz=s[1]-owner[1],s[2]-owner[2],s[3]-owner[3]
    local plane=bar.activePlane
    local limit
    if plane then
        -- The plane offset projected onto its own normal is invariant
        -- under roll. Only the normal's alignment to the receiver changes.
        local n=bar.lastB
        limit=plane.radius+ux*n[1]+uy*n[2]+uz*n[3]
        ux,uy,uz=n[1],n[2],n[3]
    else
        local radius=bar.radii[1]
        local ex,ey,ez=s[1]-a[1],s[2]-a[2],s[3]-a[3]
        local error2=ex*ex+ey*ey+ez*ez
        if error2<=(radius+1e-4)^2 then return end
        limit=.5*(error2-radius*radius)
    end
    local chain=owner.dynamicChain
    local child=chain[owner.dynamicIndex+1] or chain[owner.dynamicIndex-1]
    local x,y,z=direction(child[1]-owner[1],child[2]-owner[2],child[3]-owner[3])
    if not x then return end
    local axialU,axialV=ux*x+uy*y+uz*z,vx*x+vy*y+vz*z
    local along=ux*vx+uy*vy+uz*vz-axialU*axialV
    local across=x*(uy*vz-uz*vy)+y*(uz*vx-ux*vz)+z*(ux*vy-uy*vx)
    local span=sqrt(along*along+across*across)
    if span<1e-12 then return end
    -- Rotating around the outgoing axis leaves the two axial components
    -- fixed. The planar dot product must reach this value for containment.
    limit=plane and limit-axialU*axialV or along+limit
    if along>=limit then return end
    local slack=math.acos(clamp(limit/span,-1,1))
    local angle=math.atan2(across,along)
    -- Preserve the ten-degree sphere bound and prevent a plane from
    -- flipping a whole strip when the requested half-space is unreachable.
    local half=.5*min(plane and math.pi/3 or math.pi/18,max(0,abs(angle)-slack))
    if half<=1e-7 then return end
    local sine=angle>0 and math.sin(half) or -math.sin(half)
    local frame=over[owner.node]
    multiply(frame,x*sine,y*sine,z*sine,math.cos(half),frame)
    dynamicEndpoints(bar,over,a,bar.lastB)
end

local function rememberDynamic(p,over)
    if p.dynamic then
        for _,bar in ipairs(p.dynamic) do
            dynamicEndpoints(bar,over,bar.lastA,bar.lastB)
            if bar.activePlane or bar.activeInside or
               (bar.p.dynamicOnly and bar.isolatedSphere and bar.ownerA.rotationReaders==1 and (p.display or p.live)) then
                twistContact(bar,over)
                bar.activePlane,bar.activeInside=nil,nil
            end
        end
    end
end

-- At a fixed body pose a clear bar needs no further projection until an
-- owner, a nearby particle or the membership of its padded bounds changes.
-- An out-of-band particle cannot enter those bounds without changing the
-- generation. Offset shapes also depend on bone orientations.
local function unchangedBar(bar,cycle)
    if bar.cycle~=cycle or bar.stale then return false end
    if bar.rotateA and bar.frameA~=bar.ownerA.dynamicChain.dynamicVersion then return false end
    if bar.rotateB and bar.frameB~=bar.ownerB.dynamicChain.dynamicVersion then return false end
    if bar.seenA~=bar.ownerA.revision or bar.seenB~=bar.ownerB.revision then return false end
    local observed=bar.observed
    if #bar.nearby==0 then return true end
    for _,i in ipairs(bar.nearby) do
        if observed[i]~=bar.hits[i].state.revision then return false end
    end
    return true
end
local function observeBar(bar,cycle)
    bar.cycle,bar.seenA,bar.seenB=cycle,bar.ownerA.revision,bar.ownerB.revision
    bar.frameA,bar.frameB=bar.ownerA.dynamicChain.dynamicVersion,bar.ownerB.dynamicChain.dynamicVersion
    if #bar.nearby==0 then return end
    for _,i in ipairs(bar.nearby) do bar.observed[i]=bar.hits[i].state.revision end
end

-- With no particle receivers the group only needs a stable list of body
-- colliders. The continuous first pass uses the full swept body bounds;
-- all subsequent passes share the terminal body pose.
local function insideBodyBox(v,q)
    return v[1]>=q[1] and v[1]<=q[4] and v[2]>=q[2] and v[2]<=q[5] and v[3]>=q[3] and v[3]<=q[6]
end
local function bodyNeighbours(bar,p,sweep)
    local a,b,q=bar.a,bar.b,bar.bodyBox
    local prev=sweep and bar.lastA[1]
    local cycle=p.dynamicCycle
    if bar.boxCycle==cycle and (not prev or bar.forSweep==prev) and insideBodyBox(a,q) and insideBodyBox(b,q) then return end
    local x,y,z=min(a[1],b[1]),min(a[2],b[2]),min(a[3],b[3])
    local X,Y,Z=max(a[1],b[1]),max(a[2],b[2]),max(a[3],b[3])
    if prev then
        local u,v=bar.lastA,bar.lastB
        x,y,z=min(x,u[1],v[1]),min(y,u[2],v[2]),min(z,u[3],v[3])
        X,Y,Z=max(X,u[1],v[1]),max(Y,u[2],v[2]),max(Z,u[3],v[3])
    end
    x,y,z=x-.004,y-.004,z-.004;X,Y,Z=X+.004,Y+.004,Z+.004
    q[1],q[2],q[3],q[4],q[5],q[6]=x,y,z,X,Y,Z
    bar.boxCycle,bar.forSweep=cycle,prev
    local r=bar.shape[9]+1e-7
    x,y,z=x-r,y-r,z-r;X,Y,Z=X+r,Y+r,Z+r
    local count=0
    local mask=bar.bodyMask
    if mask.cycle~=cycle then
        for i=1,#bar.bodies do
            local c=p.cols[bar.bodies[i]]
            mask.terminal[i],mask.swept[i]=c.box,c.bounds
        end
        mask.cycle=cycle
    end
    local boxes=prev and mask.swept or mask.terminal
    for i=1,#bar.bodies do
        local box=boxes[i]
        if not box or box[3]<=Z and box[6]>=z and box[1]<=X and box[4]>=x and box[2]<=Y and box[5]>=y then
            count=count+1;bar.localBodies[count]=i
        end
    end
    bar.localCount=count
end
local function projectBodyOnly(p,over,sweep)
    local residual=0
    local cycle=p.dynamicCycle
    for n=1,#p.activeDynamic do
        local bar=p.activeDynamic[n]
        local a,b=bar.ownerA,bar.ownerB
        if bar.cleanCycle~=cycle or bar.revA~=a.revision or bar.revB~=b.revision or
           bar.rotateA and bar.frameA~=a.dynamicChain.dynamicVersion or
           bar.rotateB and bar.frameB~=b.dynamicChain.dynamicVersion then
            dynamicEndpoints(bar,over,bar.a,bar.b)
            if bar.paired then bar.lastT=nil end
            bodyNeighbours(bar,p,sweep)
            local q=bar.bodyBox
            local cursor,last,count=1,0,bar.localCount
            local moved=false
            while cursor<=count do
                local index=bar.localBodies[cursor]
                local idx=bar.bodies[index]
                local push=dynamicBody(bar,p.cols[idx],p.oldCols[idx],sweep,bar.witnesses[idx])
                if push>0 then
                    moved=true
                    if push>residual then residual=push end
                    if not insideBodyBox(bar.a,q) or not insideBodyBox(bar.b,q) then
                        -- A large correction can introduce a previously distant
                        -- body. Finish this pass in authored order.
                        for j=index+1,#bar.bodies do
                            idx=bar.bodies[j]
                            push=dynamicBody(bar,p.cols[idx],p.oldCols[idx],sweep,bar.witnesses[idx])
                            if push>residual then residual=push end
                        end
                        break
                    end
                end
                cursor=cursor+1
            end
            if moved then bar.cleanCycle=nil
            else
                bar.cleanCycle,bar.revA,bar.revB=cycle,a.revision,b.revision
                bar.frameA,bar.frameB=a.dynamicChain.dynamicVersion,b.dynamicChain.dynamicVersion
            end
        end
    end
    return residual
end

local function projectDynamic(p,over,sweep)
    if p.fastBody then return projectBodyOnly(p,over,sweep) end
    local residual=0
    if p.dynamic then
        for _,k in ipairs(p.dynamicWatch) do updateDynamicPoint(p,k) end
    end
    for _,bar in ipairs(p.activeDynamic or {}) do
        if not p.dynamicOnly or not unchangedBar(bar,p.dynamicCycle) then
        -- A link can stretch a rod owner clear of a body, only to put it
        -- back inside when length is restored. On the terminal visit test
        -- the two attachments at their reachable radii, before broad phase.
        if bar.paired and not bar.p.dynamicOnly and not sweep then
            for side=1,2 do
                local s=side==1 and bar.ownerA or bar.ownerB
                if s.dynamicIndex>1 then
                    local parent=s.dynamicChain[s.dynamicIndex-1]
                    local x,y,z=s[1]-parent[1],s[2]-parent[2],s[3]-parent[3]
                    local length=sqrt(x*x+y*y+z*z)
                    local delta=(s.animation or s).length-length
                    if length>1e-7 and abs(delta)>1e-7 then
                        local scale=delta/length
                        translateNode(s,x*scale,y*scale,z*scale,bar.p)
                        residual=max(residual,abs(delta))
                    end
                end
            end
        end
        dynamicEndpoints(bar,over,bar.a,bar.b)
        if not bar.scan then dynamicNear(bar,sweep) end
        local moved=#bar.hits>0 and dynamicParticles(bar) or 0
        local peak=moved
        if #bar.bodies>0 and not (bar.ownerA.pinned and bar.ownerB.pinned) then
            if bar.paired then bar.lastT=nil end
            if not bar.scanBodies and moved>0 then dynamicNear(bar,sweep) end
            local near,cursor,last=bar.nearBodies,1,0
            if bar.scanBodies then near=nil end
            while true do
                local index=near and near[cursor] or (not near and last+1)
                if not index or index>#bar.bodies then break end
                last,cursor=index,cursor+1
                local id=bar.bodies[index]
                moved=dynamicBody(bar,p.cols[id],p.oldCols[id],sweep,bar.witnesses[id])
                if moved>0 then near=nil;peak=max(peak,moved) end
            end
        end
        if peak>residual then residual=peak end
        if p.dynamicOnly then
            if peak>0 then bar.cycle=nil
            else observeBar(bar,p.dynamicCycle) end
        end
        end
    end
    return residual
end

local function projectGroups(p,poses,over,sweep)
    local residual=0
    if p.links then
        for _,row in ipairs(p.links) do
            residual=max(residual,linkProjection(row,poses))
            for _,cap in ipairs(row.source[6]) do
                local a,b=row.a[cap[1]],row.b[cap[1]]
                residual=max(residual,capsuleContacts(p,a,b,cap[2],a,b,cap[3]))
            end
        end
    end
    if p.dynamic then return max(residual,projectDynamic(p,over,sweep)) end
    return residual
end

-- Express an animated branch in its solved attachment frame.
local function reframe(out,pose,src,dst,q)
    local x,y,z=rotate(q,pose[1]-src[1],pose[2]-src[2],pose[3]-src[3])
    out[1],out[2],out[3]=dst[1]+x,dst[2]+y,dst[3]+z
    multiply(out,q[4],q[5],q[6],q[7],pose)
    return out
end
local function frameDelta(q,src,dst)
    local i,j,k,w=dst[4],dst[5],dst[6],dst[7]
    local a,b,c,d=-src[4],-src[5],-src[6],src[7]
    q[4],q[5],q[6],q[7]=w*a+i*d+j*c-k*b,w*b-i*c+j*d+k*a,w*c+i*b-j*a+k*d,w*d-i*a-j*b-k*c
    return q
end
function M.attachedPose(out,pose,src,dst,q)
    return reframe(out,pose,src,dst,frameDelta(q,src,dst))
end
local function branchPose(ch,states,poses,over)
    if not ch.attach then return poses end
    local src,dst=poses[ch.attach],over[ch.attach]
    local q=frameDelta(states.delta,src,dst)
    local branch=states.branch
    for _,j in ipairs(ch.j) do
        local id=j[1][1]
        branch[id]=reframe(branch[id] or {},poses[id],src,dst,q)
    end
    return branch
end
local function coneDirection(dx,dy,dz,a,b,c,dot,j)
    local cosine,sine=j[4],j[5]
    if cosine==1 and sine==0 then return dx,dy,dz end
    if dot < -1 then dot=-1 elseif dot>1 then dot=1 end
    local x,y,z=a-dx*dot,b-dy*dot,c-dz*dot
    local n=x*x+y*y+z*z
    if n<1e-14 then return dx,dy,dz end
    local inv=1/sqrt(n)
    return dx*cosine+(x*inv)*sine,dy*cosine+(y*inv)*sine,dz*cosine+(z*inv)*sine
end
-- Collision masks are immutable author data. Share this topology across
-- instances and clocks; contact history belongs to the individual instance.
local masks=setmetatable({},{__mode="k"})
local function groupsFor(ch)
    if masks[ch] then return masks[ch] end
    local groups,byCollider,previous={},{},{}
    local start,count=ch.segment_start or 1,ch.segment_count or 0
    for n=2,#ch.j do
        local current={}
        local segment=n-1>=start and n-1<start+count
        for _,idx in ipairs(ch.j[n][7]) do
            local group=byCollider[idx]
            if not group then
                group={collider=idx}
                byCollider[idx]=group;groups[#groups+1]=group
            end
            -- Sign encodes whether the previous joint also permits this collider.
            group[#group+1]=segment and (previous[idx] or n==2) and n or -n
            current[idx]=true
        end
        previous=current
    end
    masks[ch]=groups
    return groups
end
local tailSetup
function M.new(definitions,display,clockGuard,garment)
    local obj={profiles={},overrides={},collisionNodes={},garment=garment}
    for _,def in ipairs(definitions) do
        local p={def=def,display=display,clockGuard=clockGuard,cols={},oldCols={},colliders={},chains={},fat={},generation=0};obj.profiles[#obj.profiles+1]=p
        p.coupled=def.links or def.dynamic
        if p.coupled then p.nodes={} end
        local attachments,sharedRoots={},{}
        for _,ch in ipairs(def.chains) do
            if ch.attach then attachments[ch.attach]=true end
            if not ch.root_swing then sharedRoots[ch.j[1][1][1]]=true end
        end
        p.order=def.chains
        p.garmentOrder=garment and def.poseChainOrder
        for i,ch in ipairs(p.order) do
            local groups=groupsFor(ch)
            for _,group in ipairs(groups) do
                local idx=group.collider
                if not p.cols[idx] then
                    p.colliders[#p.colliders+1]=idx
                    p.cols[idx],p.oldCols[idx],p.fat[idx]={},{},{}
                end
            end
            local states={groups=groups,active={},hits={},tick=0,dynamicFollow=ch.dynamic_follow};p.chains[i]=states
            if garment then states.garmentFrames={} end
            states.contact=#groups>0 or p.coupled~=nil or states.garmentFrames~=nil
            states.fullPose=p.coupled~=nil or states.garmentFrames~=nil
            states.anchorOutput=states.fullPose or #definitions>1
            if ch.attach then
                states.branch,states.delta,states.attachSample={},{},{}
            end
            for n,j in ipairs(ch.j) do
                states[n]={node=j[1][1],before={},r=j[6],revision=0}
                if n>1 or ch.root_swing then
                    local id=j[1][1]
                    if p.nodes then
                        states[n].pinned=n==1
                        p.nodes[id]={state=states[n],radius=j[6]}
                    end
                    if attachments[id] then states.fullPose=true end
                    if attachments[id] or sharedRoots[id] then states.anchorOutput=true end
                    if not display then obj.overrides[id]={}
                    elseif states.contact then obj.collisionNodes[id]=true end
                end
            end
            -- Each authored mask requires either a swept edge or an isolated endpoint.
            for _,group in ipairs(groups) do
                for _,signed in ipairs(group) do
                    local n=math.abs(signed)
                    local k=states[n]
                    if signed>0 then
                        k.segmentBox=k.segmentBox or {}
                    else
                        k.box=k.box or {}
                    end
                end
            end
        end
        if p.coupled then
            p.authoredChains=p.chains
            if def.dynamic then
                bindDynamic(p)
                if display and def.tailRecovery and not def.links then
                    p.tails=tailSetup(p,def.tailRecovery)
                end
            end
        end
        if p.fastBody and not garment then
            local owners={}
            p.independentFrames=true
            for _,ch in ipairs(p.order) do
                if not ch.root_swing then p.independentFrames=false;break end
                for _,joint in ipairs(ch.j) do
                    local id=joint[1][1]
                    if owners[id] then p.independentFrames=false;break end
                    owners[id]=true
                end
                if not p.independentFrames then break end
            end
        end
        for index,states in ipairs(p.chains) do
            states.keepFitHistory=#states.groups>0
            states.lengthProjection=true
            for n,j in ipairs(p.order[index].j) do
                if n>1 and (j[4]>-1 or j[11]) then states.lengthProjection=false;break end
            end
        end
    end
    if garment and garment.targets then
        obj.direct={}
        for _,states in ipairs(obj.profiles[1].chains) do
            for i=2,#states do obj.direct[states[i].node]=states[i] end
        end
    end
    return obj
end

-- A hitch or teleport starts a fresh trajectory on the same rig. Keep its
-- allocated topology and buffers, discard the old sweep and contact history.
function M.reset(obj)
    obj.ratio=nil
    for _,p in ipairs(obj.profiles) do
        p.previousPose=nil
        p.swingBodies=nil
        if p.tails then p.tails.applied=nil end
        for _,idx in ipairs(p.colliders) do p.fat[idx][1]=nil end
        for _,states in ipairs(p.chains) do
            states.timeRatio,states.lastRatio=nil,nil
            states.lastTailContact=nil
            states.bounds,states.unchecked=nil,nil
            for _,k in ipairs(states) do
                k[1],k[2],k[3],k.animation=nil,nil,nil,nil
            end
            if states.contactGroups then
                for _,layout in pairs(states.contactGroups) do
                    for _,pair in ipairs(layout) do pair.embedded=nil end
                end
            end
        end
    end
end

-- A contact chain's render rotation is reconstructed from its displayed
-- edge. Independent fixed chains can publish their final particles to the
-- snapshot without copying their positions through the override table.
function M.prepareSnapshots(obj)
    local p=obj.profiles[1]
    if #obj.profiles~=1 or p.coupled then return end
    local seen,view={},{}
    for _,ch in ipairs(p.order) do
        for n=ch.root_swing and 1 or 2,#ch.j do
            local id=ch.j[n][1][1]
            if seen[id] then return end
            seen[id]=true
        end
    end
    for i,ch in ipairs(p.order) do
        local states=p.chains[i]
        states.directSnapshot=states.contact and not states.fullPose and not states.anchorOutput
        for n=ch.root_swing and 1 or 2,#ch.j do
            local id=ch.j[n][1][1]
            view[id]=states.directSnapshot and states[n] or obj.overrides[id]
        end
    end
    obj.snapshots=view
end
local function remember(state)
    local old=state.before
    old[1],old[2],old[3]=state[1],state[2],state[3]
end

-- Cache the animated edge and optional authored cone axis once per sample.
local function edgeFrame(state,j,parent,target)
    local pv,tv=parent.version,target.version
    if pv and tv and state.parentVersion==pv and state.targetVersion==tv then return end
    state.parentVersion,state.targetVersion=pv,tv
    local x,y,z=target[1]-parent[1],target[2]-parent[2],target[3]-parent[3]
    state.length=sqrt(x*x+y*y+z*z)
    if state.length>=1e-7 then
        state.ux,state.uy,state.uz=x/state.length,y/state.length,z/state.length
    else state.ux,state.uy,state.uz=0,0,1 end
    if j[11] then state.ax,state.ay,state.az=rotate(parent,j[14],j[15],j[16]) end
    if j[8] then
        local rx,ry,rz=rotate(parent,j[8],j[9],j[10])
        state.rx,state.ry,state.rz=direction(rx,ry,rz,state.ux,state.uy,state.uz)
        -- Bound the change in a normalized candidate's dot from replacing
        -- the authored axis with the animated edge. The bend rotation has
        -- operator norm one. Five times the L1 displacement plus roundoff
        -- also covers the floating-point cross-product implementation.
        if not state.ax then
            local delta=abs(state.rx-state.ux)+abs(state.ry-state.uy)+abs(state.rz-state.uz)
            state.freeDot=j[4]+5*delta+1e-9
        end
    else state.rx,state.ry,state.rz=state.ux,state.uy,state.uz end
end

local function jointAxis(state,frame,bent,qi,qj,qk,qw)
    local x,y,z=frame.ax,frame.ay,frame.az
    if bent then x,y,z=rotateBy(qi,qj,qk,qw,x,y,z) end
    local axis=state.axis or {}
    state.axis=axis
    axis[1],axis[2],axis[3]=x,y,z
    return axis
end

-- A cone only needs its rotated reference vector. Hinge and spherical
-- limits also consume the parent quaternion for their authored second axis.
local function bentReference(parent,x,y,z,dx,dy,dz)
    local ax,ay,az=parent.ux,parent.uy,parent.uz
    local w=1+ax*x+ay*y+az*z
    if w<1e-7 then
        local i,j,k,q=swing(ax,ay,az,x,y,z)
        return rotateBy(i,j,k,q,dx,dy,dz)
    end
    local i,j,k=ay*z-az*y,az*x-ax*z,ax*y-ay*x
    -- Rotate by the normalized swing without normalizing four components.
    -- Both terms of the quaternion product share its squared norm.
    local a,b,c=j*dz-k*dy,k*dx-i*dz,i*dy-j*dx
    local scale=2/(i*i+j*j+k*k+w*w)
    return dx+scale*(w*a+j*c-k*b),dy+scale*(w*b+k*a-i*c),dz+scale*(w*c+i*b-j*a)
end
local function fitChain(ch,states,first,checkProgress)
    local joints=ch.j
    local prev=states[first-1]
    local px,py,pz=prev[1],prev[2],prev[3]
    local bent=ch.bend
    local previousFrame,previousX,previousY,previousZ
    -- Only the iterative contact loops consume the convergence result.
    -- Always publish the fitted coordinates for the next loop's comparison.
    local unchanged=checkProgress
    local keepHistory=states.keepFitHistory
    -- With no cone and no convergence reader, nonzero links need only a
    -- position projection. A collapsed link resumes the regular fallback
    -- with the identical preceding direction, including midway starts.
    if states.lengthProjection then
        local n=first
        while n<=#states do
            local b=states[n]
            local x,y,z=b[1],b[2],b[3]
            local sx,sy,sz=x-px,y-py,z-pz
            local norm=sx*sx+sy*sy+sz*sz
            if norm<1e-14 then break end
            local inv=1/sqrt(norm)
            previousX,previousY,previousZ=sx*inv,sy*inv,sz*inv
            previousFrame=b.animation or b
            local length=previousFrame.length
            px,py,pz=px+previousX*length,py+previousY*length,pz+previousZ*length
            if x~=px or y~=py or z~=pz then b.revision=b.revision+1 end
            if keepHistory then
                if unchanged and (not b.fitX or abs(px-b.fitX)+abs(py-b.fitY)+abs(pz-b.fitZ)>1e-7) then unchanged=false end
                b.fitX,b.fitY,b.fitZ=px,py,pz
            end
            b[1],b[2],b[3]=px,py,pz
            n=n+1
        end
        if n>#states then return checkProgress and not unchanged end
        if previousFrame and previousFrame.length<1e-7 then
            previousX,previousY,previousZ=previousFrame.ux,previousFrame.uy,previousFrame.uz
        end
        first=n
        prev=states[n-1]
    end
    for n=first,#states do
        local b,j=states[n],joints[n]
        local f=b.animation or b
        local x,y,z=b[1],b[2],b[3]
        local sx,sy,sz=x-px,y-py,z-pz
        local norm=sx*sx+sy*sy+sz*sz
        local length=f.length
        if norm>=1e-14 then
            local scale=1/sqrt(norm)
            sx,sy,sz=sx*scale,sy*scale,sz*scale
        end
        if norm<1e-14 or f.ax or j[4]>-1 then
            local dx,dy,dz=f.rx,f.ry,f.rz
            local qi,qj,qk,qw
            if bent and n>2 then
                if not previousFrame then
                    local a=states[n-2]
                    previousFrame=prev.animation or prev
                    previousX,previousY,previousZ=direction(px-a[1],py-a[2],pz-a[3],
                        previousFrame.ux,previousFrame.uy,previousFrame.uz)
                end
                if f.ax then
                    qi,qj,qk,qw=swing(previousFrame.ux,previousFrame.uy,previousFrame.uz,
                        previousX,previousY,previousZ)
                    dx,dy,dz=rotateBy(qi,qj,qk,qw,dx,dy,dz)
                else
                    dx,dy,dz=bentReference(previousFrame,previousX,previousY,previousZ,dx,dy,dz)
                end
            end
            if norm<1e-14 then sx,sy,sz=dx,dy,dz end
            if f.ax then
                local axis=jointAxis(b,f,bent and n>2,qi,qj,qk,qw)
                local v=orientedLimit({dx,dy,dz},{sx,sy,sz},axis,j)
                sx,sy,sz=v[1],v[2],v[3]
            else
                local dot=dx*sx+dy*sy+dz*sz
                if dot<j[4] and j[4]>-1 then sx,sy,sz=coneDirection(dx,dy,dz,sx,sy,sz,dot,j) end
            end
        end
        px,py,pz=px+sx*length,py+sy*length,pz+sz*length
        if x~=px or y~=py or z~=pz then b.revision=b.revision+1 end
        if unchanged and (not b.fitX or abs(px-b.fitX)+abs(py-b.fitY)+abs(pz-b.fitZ)>1e-7) then unchanged=false end
        b[1],b[2],b[3]=px,py,pz
        if keepHistory then b.fitX,b.fitY,b.fitZ=px,py,pz end
        previousFrame=f
        if length<1e-7 then previousX,previousY,previousZ=f.ux,f.uy,f.uz
        else previousX,previousY,previousZ=sx,sy,sz end
    end
    return checkProgress and not unchanged
end

pushEdge=function(a,b,t,nx,ny,nz,depth,moveParent)
    if depth<=1e-7 then return 0 end
    local length=(b.animation or b).length
    if not moveParent then
        if t*t<1e-12 then return 0 end
        local dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
        local along=dx*nx+dy*ny+dz*nz
        local tx,ty,tz=dx-along*nx,dy-along*ny,dz-along*nz
        -- Intersect the contact plane with the tip's sphere of reach. A
        -- Cartesian push along a pinned bone would be undone by fitChain.
        local height=min(length,max(-length,along+depth/t))
        local side=sqrt(max(0,length*length-height*height))
        local tangent2=tx*tx+ty*ty+tz*tz
        if tangent2>1e-16*length*length then
            local inv=1/sqrt(tangent2)
            tx,ty,tz=tx*inv,ty*inv,tz*inv
        else
            if math.abs(nx)<.8 then tx,ty,tz=direction(0,nz,-ny,0,0,1)
            else tx,ty,tz=direction(-nz,0,nx,0,1,0) end
        end
        local x,y,z=height*nx+side*tx,height*ny+side*ty,height*nz+side*tz
        b[1],b[2],b[3]=a[1]+x,a[2]+y,a[3]+z
        return max(abs(x-dx),abs(y-dy),abs(z-dz))
    end
    -- Bound corrections in a squeeze before restoring lengths and cone limits.
    local wa=1-t
    if t==1 then
        local db=min(depth,length)
        b[1],b[2],b[3]=b[1]+db*nx,b[2]+db*ny,b[3]+db*nz
        return db
    elseif t==0 then
        local da=min(depth,length)
        a[1],a[2],a[3]=a[1]+da*nx,a[2]+da*ny,a[3]+da*nz
        return da
    end
    local scale=min(depth/(wa*wa+t*t),length/max(wa,t))
    local da,db=wa*scale,t*scale
    a[1],a[2],a[3]=a[1]+da*nx,a[2]+da*ny,a[3]+da*nz
    b[1],b[2],b[3]=b[1]+db*nx,b[2]+db*ny,b[3]+db*nz
    return max(da,db)
end

local function projectImpact(a,b,c,t,v,nx,ny,nz,ra,rb,moveParent)
    local dx=a[1]+t*(b[1]-a[1])-c[1]-v*c[4]
    local dy=a[2]+t*(b[2]-a[2])-c[2]-v*c[5]
    local dz=a[3]+t*(b[3]-a[3])-c[3]-v*c[6]
    local depth=c[8]+ra+t*(rb-ra)-dx*nx-dy*ny-dz*nz
    if depth<=1e-7 then return 0 end
    return pushEdge(a,b,t,nx,ny,nz,depth,moveParent)
end

-- A separating plane for a convex body also separates the whole tapered
-- edge when both endpoint spheres lie outside. Reuse the plane while a
-- length or angle projection moves those endpoints on its clear side.
local function supportPlane(col,x,y,z)
    local offset=col[1]*x+col[2]*y+col[3]*z
    if col[9]==1 then offset=offset+max(0,col[4]*x+col[5]*y+col[6]*z) end
    return offset+col[8]+col.worldRoundoff+1e-7
end
local function abovePlane(a,b,ra,rb,x,y,z,plane)
    return a[1]*x+a[2]*y+a[3]*z>plane+ra and b[1]*x+b[2]*y+b[3]*z>plane+rb
end

local function sweptImpact(oldA,oldB,a,b,oldCol,col,ra,rb,witness,tip)
    local ex,ey,ez,gap
    -- This axis can separate the whole swept interval even when the terminal
    -- boxes miss on another axis. contactPad includes the entire body arc.
    if witness and witness.sepX then
        local pad=col.contactPad
        local x,y,z=witness.sepX,witness.sepY,witness.sepZ
        local plane=supportPlane(col,x,y,z)
        witness.plane=plane
        if abovePlane(a,b,ra,rb,x,y,z,plane+pad) and
            Contacts.support(oldA,oldB,oldCol,ra,rb,x,y,z)>pad then return nil,nil,nil,nil,nil,true end
    end
    local near,side=Contacts.near(a,b,col,ra,rb)
    if near then
        local t,v
        local pad=col.contactPad
        t,v,ex,ey,ez,gap=Contacts.closest(a,b,col,ra,rb)
        if tip then
            -- The first point projection uses this same predicted endpoint
            -- unless an earlier contact moved it. The body is fixed this tick.
            tip.tipRevision=b.revision
            tip.tipGap,tip.tipNX,tip.tipNY,tip.tipNZ=gap,ex,ey,ez
        end
        if witness then
            witness.gap=gap
            if gap>pad then
                witness.sepX,witness.sepY,witness.sepZ=ex,ey,ez
                witness.plane=supportPlane(col,ex,ey,ez)
            else witness.plane,witness.sepX=nil,nil end
            if gap<0 then witness.s,witness.u,witness.x,witness.y,witness.z=t,v,ex,ey,ez end
        end
        if gap>pad then
            -- The terminal separating plane also separates the starting
            -- geometry. Linear endpoints and the arc bound certify the interval.
            if Contacts.support(oldA,oldB,oldCol,ra,rb,ex,ey,ez)>pad and
                Contacts.support(a,b,col,ra,rb,ex,ey,ez)>pad then return nil,nil,nil,nil,nil,true end
        elseif gap<=0 then
            -- Half-radius support stays positive on this axis. At any impact
            -- the normal must therefore be within 60 degrees of the final
            -- normal: the static surface already supplies its correction.
            local ha,hb=.5*ra,.5*rb
            if Contacts.support(oldA,oldB,oldCol,ha,hb,ex,ey,ez)+.5*oldCol[8]>pad and
                Contacts.support(a,b,col,ha,hb,ex,ey,ez)+.5*col[8]>pad then return end
        end
    else
        -- A terminal miss supplies a likely separating coordinate for the
        -- complete padded sweep, including curved capsule motion.
        local bounds=col.bounds
        if side<0 then
            local i=-side
            local lo=bounds[i]
            if a[i]+ra<lo and oldA[i]+ra<lo and b[i]+rb<lo and oldB[i]+rb<lo then
                return nil,nil,nil,nil,nil,true
            end
        else
            local hi=bounds[side+3]
            if a[side]-ra>hi and oldA[side]-ra>hi and b[side]-rb>hi and oldB[side]-rb>hi then
                return nil,nil,nil,nil,nil,true
            end
        end
    end
    local t,v,nx,ny,nz=Contacts.find(oldA,oldB,a,b,oldCol,col,ra,rb,near)
    if t and gap and gap<=0 and ex*nx+ey*ny+ez*nz>.5 then return end
    return t,v,nx,ny,nz
end

-- The cached neighbours enclose both the moving vertices and each collider's
-- curved sweep. Revalidate them after constraint projection as well as on the
-- next tick, so one contact can push an edge into a previously distant body.
local function activeContacts(states,p,first)
    local chain=states.bounds
    local rebuild=not chain
    if chain then
        local checkOld=not first and states.unchecked
        for i=first or 1,#states do
            local k=states[i]
            if k[1]<k.minX or k[1]>k.maxX or k[2]<k.minY or k[2]>k.maxY or
               k[3]<k.minZ or k[3]>k.maxZ then rebuild=true;break end
            if checkOld and k.before[1] then
                local old=k.before
                if old[1]<k.minX or old[1]>k.maxX or old[2]<k.minY or old[2]>k.maxY or
                   old[3]<k.minZ or old[3]>k.maxZ then rebuild=true;break end
            end
        end
        states.unchecked=nil
        if not rebuild and states.generation==p.generation then return states.active end
    end
    states.generation=p.generation
    -- A moving leg can invalidate the candidate list without invalidating
    -- any of the cloth bounds. Reuse those bounds across collider revisions.
    if rebuild then
        chain=chain or {}
        states.bounds=chain
        local minX,minY,minZ,maxX,maxY,maxZ
        local prevLX,prevLY,prevLZ,prevHX,prevHY,prevHZ
        for i=1,#states do
            local k=states[i]
            local old,box=k.before,k.box
            local hx,hy,hz=k[1],k[2],k[3]
            local lx,ly,lz=old[1] or hx,old[2] or hy,old[3] or hz
            if lx>hx then lx,hx=hx,lx end
            if ly>hy then ly,hy=hy,ly end
            if lz>hz then lz,hz=hz,lz end
            lx,ly,lz=lx-.015,ly-.015,lz-.015
            hx,hy,hz=hx+.015,hy+.015,hz+.015
            k.minX,k.minY,k.minZ=lx,ly,lz
            k.maxX,k.maxY,k.maxZ=hx,hy,hz
            local r=k.r
            lx,ly,lz=lx-r,ly-r,lz-r
            hx,hy,hz=hx+r,hy+r,hz+r
            if box then box[1],box[2],box[3],box[4],box[5],box[6]=lx,ly,lz,hx,hy,hz end
            local segment=k.segmentBox
            if segment then
                segment[1]=lx<prevLX and lx or prevLX
                segment[2]=ly<prevLY and ly or prevLY
                segment[3]=lz<prevLZ and lz or prevLZ
                segment[4]=hx>prevHX and hx or prevHX
                segment[5]=hy>prevHY and hy or prevHY
                segment[6]=hz>prevHZ and hz or prevHZ
            end
            if prevLX then
                if lx<minX then minX=lx end
                if ly<minY then minY=ly end
                if lz<minZ then minZ=lz end
                if hx>maxX then maxX=hx end
                if hy>maxY then maxY=hy end
                if hz>maxZ then maxZ=hz end
            else
                minX,minY,minZ,maxX,maxY,maxZ=lx,ly,lz,hx,hy,hz
            end
            prevLX,prevLY,prevLZ,prevHX,prevHY,prevHZ=lx,ly,lz,hx,hy,hz
        end
        chain[1],chain[2],chain[3],chain[4],chain[5],chain[6]=minX,minY,minZ,maxX,maxY,maxZ
    end
    local active,count=states.active,0
    local layouts=states.contactGroups
    if not layouts then layouts={};states.contactGroups=layouts end
    for i=1,#states.groups do
        local group=states.groups[i]
        local box=p.fat[group.collider]
        if not box[1] or states.hits[group]==states.tick or
            (chain[1]<=box[4] and chain[4]>=box[1] and chain[2]<=box[5] and chain[5]>=box[2] and
             chain[3]<=box[6] and chain[6]>=box[3]) then
            -- Each clock owns these immutable endpoint links. Allocate a group
            -- only when the body first reaches the chain's broad bounds.
            local layout=layouts[i]
            if not layout then
                -- Once a chain can reach a native leg collider, its fixed inputs
                -- must use observed animation, even for unlayered legacy skirts.
                if p.clockGuard and p.clockGuard[group.collider] then p.clockGuard.fixed=true end
                layout={};layouts[i]=layout
                for j=1,#group do
                    local signed=group[j]
                    local n=math.abs(signed)
                    local a,b=states[n-1],states[n]
                    local useEdge=signed>0
                    local pair={node=n,collider=group.collider,group=group,useEdge=useEdge,
                        moveParent=signed>0 and n>2,rA=a.r,rB=b.r,a=a,b=b,box=useEdge and b.segmentBox or b.box}
                    layout[j]=pair
                end
            end
            local lx,ly,lz,hx,hy,hz=box[1],box[2],box[3],box[4],box[5],box[6]
            for j=1,#layout do
                local pair=layout[j]
                local edge=pair.box
                if not lx or (edge[1]<=hx and edge[4]>=lx and edge[2]<=hy and edge[5]>=ly and
                    edge[3]<=hz and edge[6]>=lz) or (pair.tick==states.tick and (pair.t or pair.pointV)) then
                    count=count+1;active[count]=pair
                end
            end
        end
    end
    for i=count+1,#active do active[i]=nil end
    return active,true
end

local function preparePair(pair,states,p,reset)
    local n,idx=pair.node,pair.collider
    pair.tick=states.tick
    pair.simple=false
    pair.testA=nil
    pair.t,pair.pointV,pair.plane,pair.tipRevision=nil,nil,nil,nil
    local a,b,c=pair.a,pair.b,p.cols[idx]
    pair.body=c
    if c.inside then return end
    pair.edgeActive=pair.useEdge
    if pair.useEdge and n==2 and c[9]~=2 then
        -- A fixed attachment may live inside a leg or torso. The whole
        -- edge cannot clear that collider by rotating the free tip.
        -- Several chains can share this attachment. Its gap depends only on
        -- the root sphere and the current collider, not on the chain tip.
        local x,y,z,r=a[1],a[2],a[3],pair.rA
        if x~=c.rootX or y~=c.rootY or z~=c.rootZ or r~=c.rootRadius then
            local box=c.box
            -- Both embedded-root thresholds are at most two millimetres.
            -- Keep the exact distance only for roots inside this larger box.
            local pad=r+.002+c.supportRoundoff
            local gap=.003
            if z+pad>=box[3] and z-pad<=box[6] and x+pad>=box[1] and x-pad<=box[4] and
               y+pad>=box[2] and y-pad<=box[5] then
                local dx,dy,dz=x-c[1],y-c[2],z-c[3]
                if c[9]==1 and c.axis2>1e-24 then
                    local ux,uy,uz=c[4],c[5],c[6]
                    local along=ux*dx+uy*dy+uz*dz
                    if along>0 then
                        local v=along<c.axis2 and along/c.axis2 or 1
                        dx,dy,dz=dx-v*ux,dy-v*uy,dz-v*uz
                    end
                end
                gap=sqrt(dx*dx+dy*dy+dz*dz)-r-c[8]
            end
            c.rootX,c.rootY,c.rootZ,c.rootRadius,c.rootGap=x,y,z,r,gap
        end
        local gap=c.rootGap
        local release=min(.002,.05*(pair.rA+c[8]))
        pair.edgeActive=gap>(pair.embedded and release or 0)
        pair.embedded=not pair.edgeActive
    end
    if not reset and c[9]~=2 then
        local tipClear
        if pair.edgeActive then
            pair.revA,pair.revB,pair.gap=a.revision,b.revision,nil
            pair.t,pair.v,pair.nx,pair.ny,pair.nz,tipClear=sweptImpact(a.before,b.before,a,b,
                p.oldCols[idx],p.cols[idx],pair.rA,pair.rB,pair)
        end
        if not pair.moveParent and not tipClear then
            local hit,v,nx,ny,nz=sweptImpact(b.before,b.before,b,b,p.oldCols[idx],c,pair.rB,pair.rB,nil,pair)
            if hit then pair.pointV,pair.px,pair.py,pair.pz=v,nx,ny,nz end
        end
        if pair.t or pair.pointV then states.hits[pair.group]=states.tick end
    else
        pair.revA=nil
    end
    pair.simple=pair.moveParent and c[9]~=2 and pair.edgeActive and not pair.t
end

local function refreshEdge(pair,a,b,c,ra,rb)
    if Contacts.near(a,b,c,ra,rb) then
        local t,u,x,y,z,gap=Contacts.closest(a,b,c,ra,rb)
        pair.gap=gap
        if gap<0 then
            pair.s,pair.u,pair.x,pair.y,pair.z=t,u,x,y,z
        else
            pair.sepX,pair.sepY,pair.sepZ=x,y,z
            pair.plane=supportPlane(c,x,y,z)
        end
    end
end

-- Integrate the momentum of a moving capsule at the actual impact point.
-- Use only normal displacement achieved by the projection, so a pinned or
-- angle-limited edge cannot gain speed from unresolved penetration. Display
-- projections and further position iterations never apply a second impulse.
local function carryNormal(a,b,moveParent,t,nx,ny,nz,travel)
    if travel<=1e-8 then return end
    local wa=1-t
    local actualA=(a[1]-a.before[1])*nx+(a[2]-a.before[2])*ny+(a[3]-a.before[3])*nz
    local actualB=(b[1]-b.before[1])*nx+(b[2]-b.before[2])*ny+(b[3]-b.before[3])*nz
    local velA=moveParent and a.vx*nx+a.vy*ny+a.vz*nz or actualA
    local velB=b.vx*nx+b.vy*ny+b.vz*nz
    local gain=min(travel,wa*actualA+t*actualB)-wa*velA-t*velB
    if gain<=0 then return end
    if not moveParent then wa=0 end
    -- A witness arbitrarily close to an immovable attachment has no leverage.
    local mass=wa*wa+t*t
    if mass<1e-8 then return end
    local impulse=min(gain/mass,travel/max(wa,t))
    a.vx,a.vy,a.vz=a.vx+wa*impulse*nx,a.vy+wa*impulse*ny,a.vz+wa*impulse*nz
    b.vx,b.vy,b.vz=b.vx+t*impulse*nx,b.vy+t*impulse*ny,b.vz+t*impulse*nz
end

local function carryImpact(pair,p,t,u,nx,ny,nz)
    local a,b,c=pair.a,pair.b,pair.body
    local prev=p.oldCols[pair.collider]
    local dx=c[1]-prev[1]+u*(c[4]-prev[4])
    local dy=c[2]-prev[2]+u*(c[5]-prev[5])
    local dz=c[3]-prev[3]+u*(c[6]-prev[6])
    local travel=dx*nx+dy*ny+dz*nz
    carryNormal(a,b,pair.moveParent,t,nx,ny,nz,travel)
end

-- The separating normal closest to n on the unit circle p.axis = radius.
-- p is the offset from a cap centre, or its projection onto an axial slice.
local function tangentAxis(px,py,pz,nx,ny,nz,radius)
    local length2=px*px+py*py+pz*pz
    if length2<radius*radius or length2<1e-24 then return end
    local along=(px*nx+py*ny+pz*nz)/length2
    local tx,ty,tz=nx-along*px,ny-along*py,nz-along*pz
    local side2=tx*tx+ty*ty+tz*tz
    if side2<1e-16 then return end
    local normal=radius/length2
    local side=sqrt(max(0,1-normal*radius)/side2)
    return normal*px+side*tx,normal*py+side*ty,normal*pz+side*tz
end

-- A capsule is the convex hull of its end spheres. A plane supporting the
-- parent sphere can touch either cap or both (along the cylindrical side).
local function tangentPlane(a,c,r,nx,ny,nz)
    local px,py,pz=a[1]-c[1],a[2]-c[2],a[3]-c[3]
    local ux,uy,uz=c[4],c[5],c[6]
    local sphere=c[9]==0 or c.axis2<1e-24
    local dot=px*nx+py*ny+pz*nz
    local delta=sphere and 0 or ux*nx+uy*ny+uz*nz
    local clearance=dot-max(0,delta)
    if clearance>=r then return nx,ny,nz,clearance end
    if dot<r then
        local x,y,z=tangentAxis(px,py,pz,nx,ny,nz,r)
        if x and (sphere or x*ux+y*uy+z*uz<=0) then return x,y,z,r end
    end
    if sphere then return end
    if dot-delta<r then
        local x,y,z=tangentAxis(px-ux,py-uy,pz-uz,nx,ny,nz,r)
        if x and x*ux+y*uy+z*uz>=0 then return x,y,z,r end
    end
    local v=(px*ux+py*uy+pz*uz)/c.axis2
    local nd=delta/c.axis2
    local x,y,z=tangentAxis(px-v*ux,py-v*uy,pz-v*uz,nx-nd*ux,ny-nd*uy,nz-nd*uz,r)
    return x,y,z,r
end

-- Clamping a contact displacement to a cone can put it back inside the leg.
-- On the rim of the cone solve for the required normal height, choosing the
-- nearer of the two points or the furthest reachable height in a squeeze.
-- Oriented hinges and two-axis limits remain with fitChain.
local function fitContactCone(ch,states,n,nx,ny,nz)
    local j,a,b=ch.j[n],states[n-1],states[n]
    local f=b.animation or b
    local length=f.length
    if j[4]<=-1 or f.ax or length<1e-7 then return end
    local dx,dy,dz=f.rx,f.ry,f.rz
    if ch.bend and n>2 then
        local g,parent=states[n-2],a.animation or a
        local px,py,pz=direction(a[1]-g[1],a[2]-g[2],a[3]-g[3],parent.ux,parent.uy,parent.uz)
        dx,dy,dz=bentReference(parent,px,py,pz,dx,dy,dz)
    end
    local x,y,z=(b[1]-a[1])/length,(b[2]-a[2])/length,(b[3]-a[3])/length
    local dot=x*dx+y*dy+z*dz
    if dot>=j[4] then return end
    local h=x*nx+y*ny+z*nz
    local u,v,w=coneDirection(dx,dy,dz,x,y,z,dot,j)
    local c=dx*nx+dy*ny+dz*nz
    if u*nx+v*ny+w*nz<h and 1-c*c>1e-12 then
        local perp=1/sqrt(1-c*c)
        local bx,by,bz=(nx-c*dx)*perp,(ny-c*dy)*perp,(nz-c*dz)*perp
        local along=min(j[5],max(-j[5],(h-c*j[4])*perp))
        local side=sqrt(max(0,j[5]*j[5]-along*along))
        local tx,ty,tz=dy*bz-dz*by,dz*bx-dx*bz,dx*by-dy*bx
        if x*tx+y*ty+z*tz<0 then side=-side end
        u,v,w=j[4]*dx+along*bx+side*tx,j[4]*dy+along*by+side*ty,j[4]*dz+along*bz+side*tz
    end
    b[1],b[2],b[3]=a[1]+length*u,a[2]+length*v,a[3]+length*w
end

-- Preserve the first impulse. For residual overlaps solve against a common
-- support plane, so restoring the link length will not undo the correction.
local function separateEdge(ch,states,pair,terminal)
    local t,nx,ny,nz,depth=pair.s,pair.x,pair.y,pair.z,-pair.gap
    if depth<=1e-7 then return 0 end
    local a,b,c=pair.a,pair.b,pair.body
    if not terminal then return pushEdge(a,b,t,nx,ny,nz,depth,pair.moveParent) end
    local ax,ay,az=a[1],a[2],a[3]
    local bx,by,bz=b[1],b[2],b[3]
    if pair.moveParent then
        local g,f=states[pair.node-2],a.animation or a
        -- Only motion transverse to the upstream bone survives its length
        -- constraint. Limit the effective mass correction near a singularity.
        local wa=1-t
        local turn=((ax-g[1])*nx+(ay-g[2])*ny+(az-g[3])*nz)/max(1e-8,f.length)
        local mass=wa*wa+t*t
        local movable=mass-wa*wa*min(1,turn*turn)
        pushEdge(a,b,t,nx,ny,nz,depth*min(2,mass/max(1e-8,movable)),true)
        local x,y,z=direction(a[1]-g[1],a[2]-g[2],a[3]-g[3],f.ux,f.uy,f.uz)
        a[1],a[2],a[3]=g[1]+x*f.length,g[2]+y*f.length,g[3]+z*f.length
        fitContactCone(ch,states,pair.node-1,nx,ny,nz)
    end
    local r=c[8]+pair.rA
    local x,y,z,d=tangentPlane(a,c,r,nx,ny,nz)
    if not x and pair.moveParent then
        -- An embedded pivot cannot support a plane. Free the pivot on its
        -- sphere of reach before positioning the child relative to it.
        local _,_,ux,uy,uz,gap=Contacts.closest(a,a,c,pair.rA,pair.rA)
        if gap<0 then
            pushEdge(states[pair.node-2],a,1,ux,uy,uz,-gap+1e-9,false)
            x,y,z,d=tangentPlane(a,c,r,nx,ny,nz)
        end
    end
    if x then
        local f=b.animation or b
        local dx,dy,dz=direction(b[1]-a[1],b[2]-a[2],b[3]-a[3],f.ux,f.uy,f.uz)
        dx,dy,dz=dx*f.length,dy*f.length,dz*f.length
        b[1],b[2],b[3]=a[1]+dx,a[2]+dy,a[3]+dz
        local shift=c[8]+pair.rB-d-(dx*x+dy*y+dz*z)
        if shift>0 then pushEdge(a,b,1,x,y,z,shift,false) end
        fitContactCone(ch,states,pair.node,x,y,z)
    elseif not pair.moveParent then
        return pushEdge(a,b,t,nx,ny,nz,depth,false)
    end
    return max(abs(a[1]-ax),abs(a[2]-ay),abs(a[3]-az),abs(b[1]-bx),abs(b[2]-by),abs(b[3]-bz))
end

-- Discrete point rechecks only need a normal for penetrating samples.
local function displacePoint(a,b,c,r)
    local x,y,z=b[1]-c[1],b[2]-c[2],b[3]-c[3]
    if c[9]==1 and c.axis2>1e-24 then
        local ux,uy,uz=c[4],c[5],c[6]
        local along=ux*x+uy*y+uz*z
        if along>0 then
            local v=along<c.axis2 and along/c.axis2 or 1
            x,y,z=x-v*ux,y-v*uy,z-v*uz
        end
    end
    local d2=x*x+y*y+z*z
    local radius=r+c[8]
    if d2>=radius*radius then return 0 end
    local d=sqrt(d2)
    local depth=-(d-r-c[8])
    if depth<=1e-7 then return 0 end
    if d>1e-12 then return pushEdge(a,b,1,x/d,y/d,z/d,depth,false) end
    local _,_,dx,dy,dz=Contacts.closest(b,b,c,r,r)
    return pushEdge(a,b,1,dx,dy,dz,depth,false)
end

local function projectPoint(pair,c)
    local a,b,r=pair.a,pair.b,pair.rB
    if c.inside then
        local x,y,z=b[1]-c[1],b[2]-c[2],b[3]-c[3]
        local t=max(0,min(1,(x*c[4]+y*c[5]+z*c[6])*c[7]))
        x,y,z=x-t*c[4],y-t*c[5],z-t*c[6]
        local d=sqrt(x*x+y*y+z*z)
        local depth=d-max(0,c[8]-r)
        if depth>1e-7 then return pushEdge(a,b,1,-x/d,-y/d,-z/d,depth,false) end
        return 0
    end
    if c[9]==2 then
        local depth=r+c[8]-(b[1]-c[1])*c[4]-(b[2]-c[2])*c[5]-(b[3]-c[3])*c[6]
        return pushEdge(a,b,1,c[4],c[5],c[6],depth,false)
    end
    local peak=0
    if pair.pointV then
        peak=projectImpact(a,b,c,1,pair.pointV,pair.px,pair.py,pair.pz,r,r,false)
    end
    if peak==0 and pair.tipRevision==b.revision then
        if pair.tipGap < -1e-7 then return pushEdge(a,b,1,pair.tipNX,pair.tipNY,pair.tipNZ,-pair.tipGap,false) end
        return 0
    end
    local correction=displacePoint(a,b,c,r)
    if correction>peak then return correction end
    return peak
end

-- A point can move its own descendants, never an earlier joint. Traverse
-- masks in authored order and keep any incoming impact plane for this tick.
local function pointPass(contacts,start,last)
    local first,dirty=last+1,last+1
    for i=1,#contacts do
        local pair=contacts[i]
        local n=pair.node
        if n>=start then
            local peak=projectPoint(pair,pair.body)
            if peak>0 then
                local b=pair.b
                b.revision=b.revision+1
                if n<dirty then dirty=n end
                if peak>1e-7 and n<first then first=n end
            end
        end
    end
    return first,dirty
end

local function solvePoints(ch,states,p,contacts,reset)
    local tick,last=states.tick,#states
    local direct=#states.groups==1
    for i=1,#contacts do
        local pair=contacts[i]
        local c=p.cols[pair.collider]
        pair.tick,pair.body=tick,c
        pair.pointV,pair.tipRevision=nil,nil
        if c.inside or c[9]==2 then
            direct=false
        elseif not reset then
            local b,r=pair.b,pair.rB
            local old,box=b.before,c.bounds
            local hit,v,x,y,z
            if (b[1]+r>=box[1] or old[1]+r>=box[1]) and (b[1]-r<=box[4] or old[1]-r<=box[4]) and
                (b[2]+r>=box[2] or old[2]+r>=box[2]) and (b[2]-r<=box[5] or old[2]-r<=box[5]) and
                (b[3]+r>=box[3] or old[3]+r>=box[3]) and (b[3]-r<=box[6] or old[3]-r<=box[6]) then
                hit,v,x,y,z=sweptImpact(old,old,b,b,p.oldCols[pair.collider],c,r,r,nil,pair)
            else
                pair.tipRevision,pair.tipGap=b.revision,0
            end
            if hit then
                pair.pointV,pair.px,pair.py,pair.pz=v,x,y,z
                states.hits[pair.group]=tick
                direct=false
            end
        end
    end
    local first,dirty=pointPass(contacts,2,last)
    if first>last then states.unchecked=dirty<=last;return end

    -- In a squeeze the cone can put a particle back inside the body. Keep
    -- the original tolerance and 15 residual corrections after the sweep.
    -- A single exterior shape needs only its ordered list of point indices:
    -- test the changed suffix directly, including newly reached particles.
    local group=states.groups[1]
    local body=p.cols[group.collider]
    local start=1
    states.unchecked=true
    if not fitChain(ch,states,first,true) then return end
    for correction=1,15 do
        if direct then
            while start<=#group and -group[start]<dirty do start=start+1 end
            first,dirty=last+1,last+1
            for i=start,#group do
                local n=-group[i]
                local b=states[n]
                local peak=displacePoint(states[n-1],b,body,b.r)
                if peak>0 then
                    b.revision=b.revision+1
                    if n<dirty then dirty=n end
                    if peak>1e-7 and n<first then first=n end
                end
            end
        else
            -- Several bodies may push the same vertex. Refresh the sparse
            -- neighbourhood only after motion, retaining the original sweep.
            local _,changed
            if not states.singlePoints then _,changed=activeContacts(states,p,dirty) end
            if changed then
                for i=1,#contacts do
                    local pair=contacts[i]
                    if pair.tick~=tick then
                        pair.tick,pair.body=tick,p.cols[pair.collider]
                        pair.tipRevision,pair.pointV=nil,nil
                    end
                end
            end
            first,dirty=pointPass(contacts,dirty,last)
        end
        if first>last or not fitChain(ch,states,first,true) then break end
    end
    states.unchecked=true
end

local function resolveEdges(ch,states,p,reset,revisit,carry)
    if not revisit then states.tick=states.tick+1 end
    if #states.groups==0 then return end
    if p.pointOnly==nil then
        -- Preserve the coupled clock for split views and swept segments.
        local points=not (p.coupled or p.linkSchedule or p.def.contactSubset)
        if points then
            for _,chain in ipairs(p.def.chains) do
                if (chain.segment_count or 0)>0 then points=false;break end
            end
        end
        p.pointOnly=points
    end
    if p.pointOnly and #states.groups==1 then
        local group=states.groups[1]
        local id=group.collider
        if #group<=16 and not (p.clockGuard and p.clockGuard[id]) then
            -- A point can only push its own suffix. With one shape and no
            -- clock guard a short mask needs no spatial index.
            local mask=states.singlePoints
            if not mask then
                mask={}
                for i=1,#group do
                    local n=-group[i]
                    local b=states[n]
                    mask[i]={node=n,collider=id,group=group,a=states[n-1],b=b,rB=b.r}
                end
                states.singlePoints=mask
            end
            return solvePoints(ch,states,p,mask,reset)
        end
    end
    local contacts=activeContacts(states,p)
    if #contacts==0 then return end
    if p.pointOnly then return solvePoints(ch,states,p,contacts,reset) end
    local iterations=2
    -- Shared attachments can be written directly from the override table.
    -- Track their motion too when reusing edge witnesses within this tick.
    local root=states[1]
    if revisit and (states.contactX~=root[1] or states.contactY~=root[2] or states.contactZ~=root[3]) then
        root.revision=root.revision+1
    end
    states.contactX,states.contactY,states.contactZ=root[1],root[2],root[3]
    local pending=not revisit
    for i=1,#contacts do
        local pair=contacts[i]
        if not revisit or pair.tick~=states.tick then
            preparePair(pair,states,p,reset or revisit)
            pending=true
        elseif pair.testA~=pair.a.revision or pair.testB~=pair.b.revision then
            pending=true
        end
    end
    if not pending then return end
    for iteration=1,iterations do
        local first,dirty=#states+1,#states+1
        for j=1,#contacts do
            local pair=contacts[j]
            local a,b=pair.a,pair.b
            if pair.testA~=a.revision or pair.testB~=b.revision then
                pair.testA,pair.testB=a.revision,b.revision
                local ra,rb,c=pair.rA,pair.rB,pair.body
                local peak=0
                local impactT,impactU,nx,ny,nz
                if pair.simple then
                    if pair.revA~=a.revision or pair.revB~=b.revision then
                        pair.revA,pair.revB,pair.gap=a.revision,b.revision,nil
                        local plane=pair.plane
                        local x,y,z=pair.sepX,pair.sepY,pair.sepZ
                        if not plane or a[1]*x+a[2]*y+a[3]*z<=plane+ra or b[1]*x+b[2]*y+b[3]*z<=plane+rb then
                            refreshEdge(pair,a,b,c,ra,rb)
                        end
                    end
                    local gap=pair.gap
                    if gap and gap<0 then
                        peak=separateEdge(ch,states,pair,iteration==iterations)
                        if peak>0 then impactT,impactU,nx,ny,nz=pair.s,pair.u,pair.x,pair.y,pair.z end
                    end
                elseif c.inside or c[9]==2 then
                    peak=projectPoint(pair,c)
                else
                    if pair.t then
                        -- Keep the impact on its incoming side through the remainder
                        -- of the tick. Tangential motion remains unconstrained.
                        peak=projectImpact(a,b,c,pair.t,pair.v,pair.nx,pair.ny,pair.nz,ra,rb,pair.moveParent)
                        if peak>0 then impactT,impactU,nx,ny,nz=pair.t,pair.v,pair.nx,pair.ny,pair.nz end
                    end
                    local clear=false
                    if pair.edgeActive then
                        -- The continuous query already measured this exact end pose.
                        -- A preceding projection invalidates its witness immediately.
                        if peak>0 or pair.revA~=a.revision or pair.revB~=b.revision then
                            pair.revA,pair.revB=a.revision,b.revision
                            pair.gap=nil
                            local plane=pair.plane
                            if plane then
                                local x,y,z=pair.sepX,pair.sepY,pair.sepZ
                                clear=a[1]*x+a[2]*y+a[3]*z>plane+ra and b[1]*x+b[2]*y+b[3]*z>plane+rb
                            end
                            if not clear then refreshEdge(pair,a,b,c,ra,rb) end
                        end
                        local gap=pair.gap
                        if gap and gap<0 then
                            local push=separateEdge(ch,states,pair,iteration==iterations)
                            if push>peak then
                                peak=push
                                impactT,impactU,nx,ny,nz=pair.s,pair.u,pair.x,pair.y,pair.z
                            end
                        else
                            clear=true
                        end
                    end
                    -- An anchor inside the body has zero inverse mass. Its deep
                    -- contact must not mask an independently resolvable tip.
                    if not pair.moveParent then
                        if pair.pointV then
                            peak=max(peak,projectImpact(a,b,c,1,pair.pointV,pair.px,pair.py,pair.pz,rb,rb,false))
                        end
                        if not clear or pair.pointV then
                            local x,y,z=b[1],b[2],b[3]
                            local box=c.box
                            if peak==0 and pair.tipRevision==b.revision then
                                local gap=pair.tipGap
                                if gap < -1e-7 then
                                    peak=pushEdge(a,b,1,pair.tipNX,pair.tipNY,pair.tipNZ,-gap,false)
                                end
                            elseif x+rb>=box[1] and x-rb<=box[4] and y+rb>=box[2] and y-rb<=box[5] and
                                z+rb>=box[3] and z-rb<=box[6] then
                                local _,_,nx,ny,nz,gap=Contacts.closest(b,b,c,rb,rb)
                                if gap < -1e-7 then peak=max(peak,pushEdge(a,b,1,nx,ny,nz,-gap,false)) end
                            end
                        end
                    end
                end
                if peak>0 then
                    if carry and impactT and pair.impulseTick~=states.tick then
                        carryImpact(pair,p,impactT,impactU,nx,ny,nz)
                        pair.impulseTick=states.tick
                    end
                    b.revision=b.revision+1
                    if pair.moveParent then a.revision=a.revision+1 end
                    local n=pair.node
                    local moved=pair.moveParent and n-1 or n
                    if moved<dirty then dirty=moved end
                    if peak>1e-7 and moved<first then first=moved end
                end
            end
        end
        if first>#states then states.unchecked=dirty<=#states;break end
        -- Rebuild neighbours only when another sweep will consume them.
        -- A later group update visits only genuinely changed endpoints.
        if not fitChain(ch,states,first,true) or iteration==iterations then
            states.unchecked=true
            if p.coupled then
                for i=1,#contacts do
                    local pair=contacts[i]
                    pair.testA,pair.testB=pair.a.revision,pair.b.revision
                end
            end
            break
        end
        local _,changed=activeContacts(states,p,dirty)
        if changed then
            for i=1,#contacts do
                local pair=contacts[i]
                if pair.tick~=states.tick then preparePair(pair,states,p,true) end
            end
        end
    end
end

local function integrate(ch,states,poses,overrides,reset,garment)
    local joints=ch.j
    local root=states[1]
    local rootId=root.node
    local prevTarget=garment and garment.joint(rootId,true) or poses[rootId]
    local rx,ry,rz=prevTarget[1],prevTarget[2],prevTarget[3]
    local anchored=not reset and not ch.root_swing and overrides[rootId]
    local rootOldX,rootOldY,rootOldZ=root[1],root[2],root[3]
    local before=root.before
    before[1],before[2],before[3]=rootOldX,rootOldY,rootOldZ
    root[7],root[8],root[9]=rx,ry,rz
    if anchored and anchored[1] then rx,ry,rz=anchored[1],anchored[2],anchored[3] end
    root[1],root[2],root[3],root.fitX,root.fitY,root.fitZ=rx,ry,rz,rx,ry,rz
    root.vx,root.vy,root.vz=0,0,0
    local px,py,pz=rx,ry,rz
    local oldPx,oldPy,oldPz=rootOldX,rootOldY,rootOldZ
    local force=ch.force
    local fx,fy,fz=force[1],force[2],force[3]
    local bend,last=ch.bend,#joints
    local ratio=states.timeRatio
    if ratio then
        local square=ratio*ratio
        fx,fy,fz=fx*square,fy*square,fz*square
    end
    local qi,qj,qk,qw=0,0,0,1
    for n=2,last do
        local k,j=states[n],joints[n]
        if garment and n>2 then prevTarget=garment.joint(states[n-1].node,true) end
        local target=garment and garment.joint(k.node,false) or poses[k.node]
        edgeFrame(k,j,prevTarget,target)
        local x,y,z=target[1],target[2],target[3]
        local oldX,oldY,oldZ=k[1],k[2],k[3]
        before=k.before
        before[1],before[2],before[3]=oldX,oldY,oldZ
        if reset then
            px,py,pz=x,y,z
            k.vx,k.vy,k.vz=0,0,0
        else
            local length=k.length
            local ux,uy,uz=k.ux,k.uy,k.uz
            local dx,dy,dz=ux,uy,uz
            local spring,damping=j[2],j[3]
            local retain=1-damping
            if ratio then
                -- Velocity is stored per authored tick. Drag compounds in
                -- time; a force or a spring changes position with dt squared.
                retain=clamp(retain,0,1)^ratio
                damping=1-retain
                retain=retain*ratio
                spring=1-clamp(1-spring,0,1)^(ratio*ratio)
            end
            local cx=oldX+k.vx*retain+(x-k[7])*damping+fx
            local cy=oldY+k.vy*retain+(y-k[8])*damping+fy
            local cz=oldZ+k.vz*retain+(z-k[9])*damping+fz
            local gx,gy,gz=x,y,z
            local turned=bend and n>2
            if bend then
                if turned then dx,dy,dz=rotateBy(qi,qj,qk,qw,ux,uy,uz) end
                gx=oldPx+rx-rootOldX+dx*length
                gy=oldPy+ry-rootOldY+dy*length
                gz=oldPz+rz-rootOldZ+dz*length
            end
            local sx,sy,sz=cx+(gx-cx)*spring-px,cy+(gy-cy)*spring-py,cz+(gz-cz)*spring-pz
            local norm=sx*sx+sy*sy+sz*sz
            if norm>=1e-14 then
                local scale=1/sqrt(norm)
                sx,sy,sz=sx*scale,sy*scale,sz*scale
            end
            -- The spring already rotates the animated axis into this parent's
            -- swing. Strict separation from the authored cone boundary certifies
            -- a free direction without evaluating its second quaternion rotation.
            local inside=norm>=1e-14 and k.freeDot and dx*sx+dy*sy+dz*sz>k.freeDot
            if not inside and (norm<1e-14 or k.ax or j[4]>-1) then
                if j[8] then
                    dx,dy,dz=k.rx,k.ry,k.rz
                    if turned then dx,dy,dz=rotateBy(qi,qj,qk,qw,dx,dy,dz) end
                end
                if norm<1e-14 then sx,sy,sz=dx,dy,dz end
                if k.ax then
                    local v=orientedLimit({dx,dy,dz},{sx,sy,sz},jointAxis(k,k,turned,qi,qj,qk,qw),j)
                    sx,sy,sz=v[1],v[2],v[3]
                else
                    local dot=dx*sx+dy*sy+dz*sz
                    if dot<j[4] and j[4]>-1 then sx,sy,sz=coneDirection(dx,dy,dz,sx,sy,sz,dot,j) end
                end
            end
            px,py,pz=px+sx*length,py+sy*length,pz+sz*length
            -- Velocity contains the prediction, before any contact displacement.
            k.vx,k.vy,k.vz=px-oldX,py-oldY,pz-oldZ
            if ratio then k.vx,k.vy,k.vz=k.vx/ratio,k.vy/ratio,k.vz/ratio end
            if bend and n<last then
                if length<1e-7 then sx,sy,sz=ux,uy,uz end
                qi,qj,qk,qw=swing(ux,uy,uz,sx,sy,sz)
            end
        end
        k[1],k[2],k[3],k.fitX,k.fitY,k.fitZ=px,py,pz,px,py,pz
        k[7],k[8],k[9]=x,y,z
        oldPx,oldPy,oldPz=oldX,oldY,oldZ
        if garment and (n>2 or ch.root_swing) then
            -- Joint n-1's actual orientation is defined by its outgoing edge.
            -- Publish it before evaluating any downstream rule on this chain.
            local parent=states[n-1]
            local actual=parent.provisional or {}
            parent.provisional=actual
            actual[1],actual[2],actual[3]=parent[1],parent[2],parent[3]
            local ax,ay,az=k.ux,k.uy,k.uz
            local bx,by,bz=direction(px-parent[1],py-parent[2],pz-parent[3],ax,ay,az)
            local i,jj,l,w=swing(ax,ay,az,bx,by,bz)
            multiply(actual,i,jj,l,w,prevTarget)
            garment.publish(parent.node,actual)
        end
        prevTarget=target
    end
    if garment then garment.joint(states[last].node,true) end
end

local function writeOverrides(ch,states,poses,overrides,positionsOnly,published)
    if positionsOnly and states.directSnapshot then return end
    local first=ch.root_swing and 1 or 2
    local last=#states
    if positionsOnly and not states.fullPose then
        for n=first,last do
            local k=states[n]
            local out=overrides[k.node]
            out[1],out[2],out[3],out[4]=k[1],k[2],k[3],nil
        end
        return
    end
    poses=states.garmentFrames or states.branch or poses
    local i,j,l,w
    for n=first,last-1 do
        local parent,child=states[n],states[n+1]
        local out=overrides[parent.node]
        local x,y,z=parent[1],parent[2],parent[3]
        out[1],out[2],out[3]=x,y,z
        local missing=not published or not published[n]
        if missing or n==last-1 and ch.root_swing and not published[last] then
            local f=child.animation or child
            local ax,ay,az=f.ux,f.uy,f.uz
            local bx,by,bz=direction(child[1]-x,child[2]-y,child[3]-z,ax,ay,az)
            i,j,l,w=swing(ax,ay,az,bx,by,bz)
            if missing then multiply(out,i,j,l,w,poses[parent.node]) end
        end
    end
    local tip=states[last]
    local out,src=overrides[tip.node],poses[tip.node]
    out[1],out[2],out[3]=tip[1],tip[2],tip[3]
    if states.garmentFrames then
        -- Reuse the parent's last swing only when the loop computed it from
        -- the tip's own axis. A pinned two-joint chain never enters the loop.
        if first==last or (published and published[last-1]) then
            local parent=states[last-1]
            local axis=tip.animation or tip
            local ax,ay,az=axis.ux,axis.uy,axis.uz
            local bx,by,bz=direction(tip[1]-parent[1],tip[2]-parent[2],tip[3]-parent[3],ax,ay,az)
            i,j,l,w=swing(ax,ay,az,bx,by,bz)
        end
        multiply(out,i,j,l,w,src)
    elseif ch.root_swing then
        if not published or not published[last] then multiply(out,i,j,l,w,src) end
    else out[4],out[5],out[6],out[7]=src[4],src[5],src[6],src[7] end
end
-- Optional display-only two-link recovery. Resolve this after the regular
-- dynamic and longitudinal contacts; all trials use the same solved pose.
tailSetup=function(p,selection)
    -- A correction at an earlier joint can reach the tip through follow or
    -- the reach extension of a cross-chain capsule. Ignore inert selections.
    local movable={}
    local function markOwner(state,bar)
        if state.pinned then return end
        local chain=state.dynamicChain
        local crosses=bar.ownerA.dynamicChain~=bar.ownerB.dynamicChain
        if state.dynamicIndex>=#chain-2 or crosses and
            ((chain.dynamicFollow or 0)>0 or bar.atJoints and state.dynamicIndex>2) then
            movable[chain]=true
        end
    end
    for _,bar in ipairs(p.activeDynamic) do
        markOwner(bar.ownerA,bar)
        markOwner(bar.ownerB,bar)
        for _,node in ipairs(bar.hits) do
            local chain=node.state.dynamicChain
            if node.state.dynamicIndex>=#chain-2 then movable[chain]=true end
        end
    end
    local sites={}
    local selected={}
    local affected={}
    local attachment={}
    for _,ch in ipairs(p.order) do if ch.attach then attachment[ch.attach]=true end end
    for _,index in ipairs(selection) do
        local ch,ss=p.def.chains[index],p.authoredChains[index]
        if movable[ss] and not selected[ss] and #ss>=3 then
            local n=#ss
            -- The two-link construction has no authored angular-limit solve.
            if ch.j[n][4]<=-1 and ch.j[n-1][4]<=-1 and not ch.j[n][11] and not ch.j[n-1][11] and
               not attachment[ss[n].node] and not attachment[ss[n-1].node] and not attachment[ss[n-2].node] then
                local site={states=ss,ch=ch,a=ss[n-2],b=ss[n-1],c=ss[n],oldB={},oldC={}}
                sites[#sites+1]=site
                selected[ss]=site
                affected[site.a],affected[site.b],affected[site.c]=true,true,true
            end
        end
    end
    if #sites==0 then return end
    local checks={}
    for _,site in ipairs(sites) do
        local masks={}
        for _,group in ipairs(site.states.groups) do
            for _,signed in ipairs(group) do
                local i=abs(signed)
                if i>=#site.states-1 then
                    local bodies=masks[signed]
                    if not bodies then
                        bodies={}
                        masks[signed]=bodies
                        local a,b=site.states[signed>0 and i-1 or i],site.states[i]
                        checks[#checks+1]={newA=a,newB=b,bodies=bodies,ra=a.r,rb=b.r,oldA={},oldB={},gaps={}}
                    end
                    bodies[#bodies+1]=group.collider
                end
            end
        end
    end
    -- Before each recovery rememberDynamic stores the solved pose in lastA/lastB.
    -- One candidate pair per moving shape serves its body and all particles.
    local particles,moving={},{}
    for _,bar in ipairs(p.dynamic) do
        local attached=affected[bar.ownerA] or affected[bar.ownerB]
        local pair
        if attached and (#bar.bodies>0 or #bar.hits>0) then
            if bar.shape[10]==2 or bar.shape[11] then return end
            pair={bar=bar,oldA=bar.lastA,oldB=bar.lastB,newA={},newB={}}
            moving[#moving+1]=pair
            if #bar.bodies>0 then
                pair.bodies,pair.ra,pair.rb,pair.gaps=bar.bodies,bar.shape[9],bar.shape[9],{}
                checks[#checks+1]=pair
            end
        end
        local needsFrame=attached and #bar.bodies==0
        for _,node in ipairs(bar.hits) do
            if attached or affected[node.state] then
                if bar.shape[10]==2 or bar.shape[11] then return end
                local a,b=bar.lastA,bar.lastB
                if pair then a,b=pair.newA,pair.newB end
                particles[#particles+1]={bar=bar,target=node.state,radius=bar.shape[9]+node.radius,
                    oldA=bar.lastA,oldB=bar.lastB,oldTarget={},newA=a,newB=b,needsFrame=needsFrame}
                needsFrame=false
            end
        end
    end
    for _,item in ipairs(checks) do
        for _,id in ipairs(item.bodies) do
            local shape=p.def.cols[id]
            if shape[10]==2 or shape[11] then return end
        end
    end
    -- Do not let unsupported selections change solver flags or clock choice.
    for _,site in ipairs(sites) do site.states.tailSite=site end
    if p.dynamicOnly then
        for _,bar in ipairs(p.dynamic) do
            local target=#bar.bodies==1 and p.def.cols[bar.bodies[1]]
            local owner=selected[bar.ownerA.dynamicChain] or selected[bar.ownerB.dynamicChain]
            bar.relax=owner and bar.shape[10]==1 and not bar.atJoints and bar.ownerA~=bar.ownerB
                      and #bar.hits==0 and target and target[10]~=2 and not target[11]
        end
    end
    return {sites=sites,checks=checks,particles=particles,moving=moving}
end
local function tailCopy(out,v)
    out[1],out[2],out[3]=v[1],v[2],v[3]
end
local function tailTrial(site,goal,f)
    local a,b,c=site.a,site.b,site.c
    local ob,oc=site.oldB,site.oldC
    local l1,l2=(b.animation or b).length,(c.animation or c).length
    if not l1 or not l2 then return false end
    local dx,dy,dz=oc[1]+(goal[1]-oc[1])*f-a[1],oc[2]+(goal[2]-oc[2])*f-a[2],oc[3]+(goal[3]-oc[3])*f-a[3]
    local d=sqrt(dx*dx+dy*dy+dz*dz)
    if d<1e-7 or l1<1e-7 or l2<1e-7 then return false end
    dx,dy,dz=dx/d,dy/d,dz/d
    d=max(1e-7,max(abs(l1-l2),min(l1+l2,d)))
    local h=min(l1,max(-l1,(l1*l1-l2*l2+d*d)/(2*d)))
    local radius=sqrt(max(0,l1*l1-h*h))
    local x,y,z=ob[1]-a[1],ob[2]-a[2],ob[3]-a[3]
    local along=x*dx+y*dy+z*dz
    x,y,z=x-along*dx,y-along*dy,z-along*dz
    local norm=sqrt(x*x+y*y+z*z)
    if norm<1e-9 then
        if abs(dx)<.8 then x,y,z=0,dz,-dy else x,y,z=-dz,0,dx end
        norm=sqrt(x*x+y*y+z*z)
    end
    local k=radius/norm
    b[1],b[2],b[3]=a[1]+h*dx+k*x,a[2]+h*dy+k*y,a[3]+h*dz+k*z
    c[1],c[2],c[3]=a[1]+d*dx,a[2]+d*dy,a[3]+d*dz
    return true
end
local function validTail(p,items,over,pad)
    for index,v in ipairs(items) do
        local a,b=v.newA,v.newB
        if v.bar then dynamicEndpoints(v.bar,over,a,b) end
        local ax,ay,az=v.oldA[1],v.oldA[2],v.oldA[3]
        local bx,by,bz=v.oldB[1],v.oldB[2],v.oldB[3]
        local r=max(v.ra,v.rb)+pad
        local lz,hz=min(az,bz,a[3],b[3])-r,max(az,bz,a[3],b[3])+r
        local lx,hx=min(ax,bx,a[1],b[1])-r,max(ax,bx,a[1],b[1])+r
        local ly,hy=min(ay,by,a[2],b[2])-r,max(ay,by,a[2],b[2])+r
        for _,id in ipairs(v.bodies) do
            local col=p.cols[id]
            local box=col.box
            if lz<=box[6] and hz>=box[3] and lx<=box[4] and hx>=box[1] and ly<=box[5] and hy>=box[2] then
                local old=v.gaps[id]
                if not old then
                    local _,_,_,_,_,gap=Contacts.closest(v.oldA,v.oldB,col,v.ra,v.rb)
                    old=min(pad,gap);v.gaps[id]=old
                end
                local _,_,x,y,z,gap=Contacts.closest(a,b,col,v.ra,v.rb)
                -- A smaller recovery trial frequently meets the same limiting
                -- edge. Check it first next time, with the current geometry.
                if gap<old-1e-7 or Contacts.support(v.oldA,v.oldB,col,v.ra,v.rb,x,y,z)<old-1e-7 then
                    items[1],items[index]=v,items[1]
                    return false
                end
            end
        end
    end
    return true
end
local function tailParticleGap(a,b,s,r)
    local dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
    local x,y,z=s[1]-a[1],s[2]-a[2],s[3]-a[3]
    local length=dx*dx+dy*dy+dz*dz
    local t=length>1e-14 and min(1,max(0,(x*dx+y*dy+z*dz)/length)) or 0
    x,y,z=x-t*dx,y-t*dy,z-t*dz
    local d=sqrt(x*x+y*y+z*z)
    if d<1e-10 then return -r,0,0,0 end
    return d-r,x/d,y/d,z/d
end
local function validTailParticles(items,over,pad)
    for _,v in ipairs(items) do
        local a,b,s=v.newA,v.newB,v.target
        -- Body checks run first. For a particle-only bar the first receiver
        -- supplies the same pair to every later receiver in this trial.
        if v.needsFrame then dynamicEndpoints(v.bar,over,a,b) end
        local oa,ob,os=v.oldA,v.oldB,v.oldTarget
        local nearby=true
        for axis=1,3 do
            local lo=min(oa[axis],ob[axis],a[axis],b[axis])-v.radius-pad
            local hi=max(oa[axis],ob[axis],a[axis],b[axis])+v.radius+pad
            if min(s[axis],os[axis])>hi or max(s[axis],os[axis])<lo then nearby=false;break end
        end
        if nearby then
            local old=v.gap
            if not old then
                local clearance=tailParticleGap(oa,ob,os,v.radius)
                old=min(pad,clearance);v.gap=old
            end
            local gap,x,y,z=tailParticleGap(a,b,s,v.radius)
            if gap<old-1e-7 then return false end
            local sa=(os[1]-oa[1])*x+(os[2]-oa[2])*y+(os[3]-oa[3])*z
            local sb=(os[1]-ob[1])*x+(os[2]-ob[2])*y+(os[3]-ob[3])*z
            if min(sa,sb)-v.radius<old-1e-7 then return false end
        end
    end
    return true
end
-- Only orientations used by offset dynamic shapes are consumed inside the
-- coupling loop. Publish all bone outputs after the last contact projection.
local function publishOffsetFrames(ch,states,poses,over,first,trial)
    local frames=states.groupFrames
    if not frames then return end
    local last=#states
    -- A recovery trial must use the tip rotation that writeOverrides will
    -- publish on acceptance, including a guided chain with a pinned root.
    local tipFrame=frames[last] and (ch.root_swing or trial and states.garmentFrames)
    for n=max(first-1,ch.root_swing and 1 or 2),last-1 do
        if frames[n] or n==last-1 and tipFrame then
            local parent,child=states[n],states[n+1]
            local f=child.animation or child
            local ax,ay,az=f.ux,f.uy,f.uz
            local x,y,z=direction(child[1]-parent[1],child[2]-parent[2],child[3]-parent[3],ax,ay,az)
            local i,j,k,w=swing(ax,ay,az,x,y,z)
            if frames[n] then multiply(over[parent.node],i,j,k,w,poses[parent.node]) end
            if n==last-1 and tipFrame then multiply(over[child.node],i,j,k,w,poses[child.node]) end
        end
    end
end
local function recoverTails(p,poses,over,dt)
    local data=p.tails
    if not data then return end
    local active=false
    for _,site in ipairs(data.sites) do
        local states=site.states
        local touched=states.lastTailContact
        site.try=false
        if touched then
            local goal=(states.garmentFrames or states.branch or poses)[site.c.node]
            local c=site.c
            local dx,dy,dz=c[1]-goal[1],c[2]-goal[2],c[3]-goal[3]
            if dx*dx+dy*dy+dz*dz>1e-6 then
                site.try=true
                tailCopy(site.oldB,site.b)
                tailCopy(site.oldC,c)
                active=true
            end
        end
    end
    if not active then
        data.applied=nil
        return
    end
    for _,v in ipairs(data.checks) do
        if not v.bar then
            tailCopy(v.oldA,v.newA)
            tailCopy(v.oldB,v.newB)
        end
        for _,id in ipairs(v.bodies) do v.gaps[id]=nil end
    end
    for _,v in ipairs(data.particles) do
        tailCopy(v.oldTarget,v.target);v.gap=nil
    end
    local accepted=false
    local fraction=min(1,(data.applied or 0)+2.5*dt)
    for attempt=1,7 do
        for _,site in ipairs(data.sites) do
            if site.try then
                local target=site.states.garmentFrames or site.states.branch or poses
                if not tailTrial(site,target[site.c.node],fraction*site.fade) then
                    tailCopy(site.b,site.oldB);tailCopy(site.c,site.oldC)
                end
                -- Candidate geometry reads positions from states. Only offset
                -- shapes consume a rotation before this trial has been accepted.
                publishOffsetFrames(site.ch,site.states,target,over,#site.states-1,true)
            end
        end
        if validTail(p,data.checks,over,.01) and validTailParticles(data.particles,over,.01) then accepted=true;break end
        fraction=fraction*.5
    end
    for _,site in ipairs(data.sites) do
        if site.try then
            if not accepted then
                tailCopy(site.b,site.oldB);tailCopy(site.c,site.oldC)
            else
                site.b.revision=site.b.revision+1;site.c.revision=site.c.revision+1
            end
            if accepted or site.states.groupFrames then writeOverrides(site.ch,site.states,poses,over) end
        end
    end
    data.applied=accepted and fraction or 0
    if accepted then
        for _,item in ipairs(data.moving) do
            tailCopy(item.bar.lastA,item.newA)
            tailCopy(item.bar.lastB,item.newB)
        end
    end
end

local function tailWeight(p,states,ch,target,dt,reset)
    -- A recently pushed chain can have a large contact offset. Bias its
    -- display seed toward animation before applying all collision constraints.
    -- Fade over a sixth of a second after contact. Reduce the bias during a
    -- fast root swing, using quaternion chord length to estimate turn rate.
    local tailBias=0
    if p.tails and p.tailClock and states.lastTailContact and not reset then
        local elapsed=dt or 1/60
        local remaining=1-(p.tailClock-states.lastTailContact)*6
        if remaining<=0 then
            states.lastTailContact=nil
            return 0
        end
        states.tailSite.fade=remaining
        local node=ch.j[1][1][1]
        local last=p.sweepStart and p.sweepStart[node]
        if last then
            local now=target[node]
            local cosine=abs(now[4]*last[4]+now[5]*last[5]+now[6]*last[6]+now[7]*last[7])
            local speedSquared=8*max(0,1-min(1,cosine))/max(1e-8,elapsed^2)
            remaining=remaining/(1+speedSquared/16)
        end
        tailBias=remaining*min(1,elapsed*21)/(#ch.j-1)
    end
    return tailBias
end

-- For point-only chains, fit, verify the cached candidate bounds and publish
-- an optional position snapshot in the same pass. A push invalidates the snapshot.
-- Anisotropic cones, inside/plane colliders and swept edges use the full solver.
local function fitPoints(states,over)
    local prev=states[1]
    local px,py,pz=prev[1],prev[2],prev[3]
    local inside=not states.pointList and #states.groups>0 and not states.unchecked and px>=prev.minX and px<=prev.maxX and
        py>=prev.minY and py<=prev.maxY and pz>=prev.minZ and pz<=prev.maxZ
    if over and states.chain.root_swing then
        local out=over[prev.node]
        out[1],out[2],out[3]=px,py,pz
    end
    local previousFrame,previousX,previousY,previousZ
    local changed=false
    local ch=states.chain
    local joints=ch.j
    for n=2,#states do
        local b=states[n]
        local x,y,z=b[1],b[2],b[3]
        local sx,sy,sz=x-px,y-py,z-pz
        local norm=sx*sx+sy*sy+sz*sz
        local f=b.animation or b
        if norm>=1e-14 then
            local scale=1/sqrt(norm)
            sx,sy,sz=sx*scale,sy*scale,sz*scale
        end
        local j=joints[n]
        if norm<1e-14 or j[4]>-1 then
            local dx,dy,dz=f.rx,f.ry,f.rz
            if ch.bend and n>2 then
                dx,dy,dz=bentReference(previousFrame,previousX,previousY,previousZ,dx,dy,dz)
            end
            if norm<1e-14 then sx,sy,sz=dx,dy,dz end
            local dot=dx*sx+dy*sy+dz*sz
            if dot<j[4] and j[4]>-1 then sx,sy,sz=coneDirection(dx,dy,dz,sx,sy,sz,dot,j) end
        end
        local length=f.length
        px,py,pz=px+sx*length,py+sy*length,pz+sz*length
        if x~=px or y~=py or z~=pz then
            b.revision=b.revision+1
            changed=true
        end
        b[1],b[2],b[3]=px,py,pz
        b.fitX,b.fitY,b.fitZ=px,py,pz
        if over then
            local out=over[b.node]
            out[1],out[2],out[3]=px,py,pz
        end
        if inside and (px<b.minX or px>b.maxX or py<b.minY or py>b.maxY or pz<b.minZ or pz>b.maxZ) then
            inside=false
        end
        previousFrame=f
        if length<1e-7 then previousX,previousY,previousZ=f.ux,f.uy,f.uz
        else previousX,previousY,previousZ=sx,sy,sz end
    end
    return changed,inside
end

-- Repeated point-only contacts need no edge sweep or new trajectory.
-- Cache a separating plane for each external sphere/capsule on this tick.
-- The slop is smaller than the support margin; borderline cases still take
-- the original closest-point operation and projection in authored order.
local function revisitPoints(ch,states,p,inside,start)
    local points=states.pointList
    local contacts=points or (inside and states.active or activeContacts(states,p))
    if start and start>2 and points and points.clear then contacts=points.suffix[start] end
    local pushed,clear=false,false
    for iteration=1,2 do
        local touched=#states+1
        local first,dirty=#states+1,#states+1
        for i=1,#contacts do
            local pair=contacts[i]
            if pair.tick~=states.tick then preparePair(pair,states,p,true) end
            local a,b=pair.a,pair.b
            local c,rb=pair.body,pair.rB
            local x,y,z=b[1],b[2],b[3]
            local box=c.box
            -- Only a retained sweep can push a tip outside the terminal
            -- bounds. Links may move it back inside on any later visit.
            if (pair.pointV or (x+rb>=box[1] and x-rb<=box[4] and z+rb>=box[3] and
                z-rb<=box[6] and y+rb>=box[2] and y-rb<=box[5])) and
                (iteration==1 or pair.testA~=a.revision or pair.testB~=b.revision) then
                pair.testA,pair.testB=a.revision,b.revision
                local peak=0
                if pair.pointV then
                    if pair.node<touched then touched=pair.node end
                    pushed=true
                    peak=projectImpact(a,b,c,1,pair.pointV,pair.px,pair.py,pair.pz,rb,rb,false)
                    x,y,z=b[1],b[2],b[3]
                end
                if peak==0 and pair.tipRevision==b.revision then
                    if pair.tipGap < -1e-7 then
                        pushed=true
                        peak=pushEdge(a,b,1,pair.tipNX,pair.tipNY,pair.tipNZ,-pair.tipGap,false)
                    end
                elseif not pair.plane or x*pair.sepX+y*pair.sepY+z*pair.sepZ<=pair.plane then
                    if not pair.pointV or (x+rb>=box[1] and x-rb<=box[4] and y+rb>=box[2] and
                        y-rb<=box[5] and z+rb>=box[3] and z-rb<=box[6]) then
                        local _,_,nx,ny,nz,gap=Contacts.closest(b,b,c,rb,rb)
                        if gap < -1e-7 then
                            pushed=true
                            peak=max(peak,pushEdge(a,b,1,nx,ny,nz,-gap,false))
                        elseif gap>1e-6 then
                            pair.sepX,pair.sepY,pair.sepZ=nx,ny,nz
                            pair.plane=supportPlane(c,nx,ny,nz)+rb
                        end
                    end
                end
                if peak>0 then
                    if pair.node<touched then touched=pair.node end
                    b.revision=b.revision+1
                    if pair.node<dirty then dirty=pair.node end
                    if peak>1e-7 and pair.node<first then first=pair.node end
                end
            end
        end
        if first>#states then
            states.unchecked=dirty<=#states
            clear=touched>#states
            break
        end
        if not fitChain(ch,states,first,true) or iteration==2 then states.unchecked=true;break end
        -- Only this suffix was refitted. A swept point stays in the
        -- suffix even if this particular projection did not move it.
        if not points then activeContacts(states,p,dirty)
        elseif touched>2 then contacts=points.suffix[touched] end
    end
    if points then points.clear=clear end
    return pushed
end

-- Refresh the actual transforms read by the next projection. Even an
-- off-centre capsule only reads the rotations of its two attachments.
-- The per-pass schedule never freezes a lever arm, regardless of its size.
local function offsetStripRows(p)
    local required,rows={},{}
    for _,bar in ipairs(p.dynamic) do
        if not bar.atJoints then
            local c=bar.shape
            if bar.rotateA then required[c[1]]=true end
            if bar.rotateB then required[c[2]]=true end
        end
    end
    for _,row in ipairs(p.stripRows) do
        if required[row[5]] then
            rows[#rows+1]=row
            required[row[5]]=nil
        end
    end
    -- Ordinary links have no transverse frame. Refresh only the chains
    -- owning these attachments, leaving other rotations for final output.
    if next(required) then
        rows.owners={}
        for n,ch in ipairs(p.order) do
            local publish=false
            for j=ch.root_swing and 1 or 2,#ch.j do
                local node=ch.j[j][1][1]
                if required[node] then
                    required[node]=nil
                    publish=true
                end
            end
            if publish then rows.owners[#rows.owners+1]=n end
        end
    end
    if not next(required) then return rows end
end

-- Attachments and driven roots can consume another chain's output mid-pass.
-- Every linked profile gets a schedule. When chains read provisional frames
-- keep their authored order, but compute intermediate rotations only for
-- actual readers. Only displaced ends need the attachment orientation.
local function bindLinkSchedule(p,over)
    local driven,required={},{}
    local ordered=p.def.nested
    for _,ch in ipairs(p.order) do
        if ch.attach then
            ordered=true
            required[ch.attach]=true
        end
        for i=ch.root_swing and 1 or 2,#ch.j do
            local node=ch.j[i][1][1]
            if driven[node] then
                ordered=true
                required[node]=true
            end
            driven[node]=true
        end
    end
    for _,ch in ipairs(p.order) do
        local root=ch.j[1][1][1]
        if not ch.root_swing and (driven[root] or over[root]) then ordered=true end
    end
    if not ordered and p.dynamicRotation then
        p.offsetRows=offsetStripRows(p)
        ordered=not p.offsetRows
    end
    if not ordered then return 'islands' end

    for _,bar in ipairs(p.dynamic or {}) do
        if not bar.atJoints then
            if bar.rotateA then required[bar.shape[1]]=true end
            if bar.rotateB then required[bar.shape[2]]=true end
        end
    end
    p.deferred={}
    for n,ch in ipairs(p.order) do
        local states=p.chains[n]
        for i=ch.root_swing and 1 or 2,#states do
            if required[states[i].node] then states.publishFrames=true end
        end
        if not states.publishFrames then
            p.deferred[#p.deferred+1]=n
        end
    end
    return 'ordered'
end

-- A small final projection changes particle history, not the last complete
-- pose. Reconstruct its rotations once from the saved joint positions.
local function finishOrdered(p,poses,over)
    for _,n in ipairs(p.deferred) do
        local ch,states=p.order[n],p.chains[n]
        for i=1,#states do
            local k=states[i]
            k.savedX,k.savedY,k.savedZ=k[1],k[2],k[3]
            k[1],k[2],k[3]=k.completeX,k.completeY,k.completeZ
        end
        writeOverrides(ch,states,poses,over)
    end
    -- The caller publishes strip twist from the final particle history.
    for _,n in ipairs(p.deferred) do
        for _,k in ipairs(p.chains[n]) do
            k[1],k[2],k[3]=k.savedX,k.savedY,k.savedZ
        end
    end
end

-- Cache connected components once. A bar can write both its own endpoints
-- and any eligible particle. Include them even if this tick's broad phase misses.
local function bindIslands(p)
    local owner={}
    local parent={}
    local function root(i)
        while parent[i]~=i do i=parent[i] end
        return i
    end
    local function join(a,b)
        parent[root(b)]=root(a)
    end
    for i,states in ipairs(p.chains) do
        parent[i]=i
        owner[states]=i
        for _,k in ipairs(states) do owner[k]=i end
    end
    for _,row in ipairs(p.links) do
        local a=owner[row.a]
        join(a,owner[row.b])
        for _,cap in ipairs(row.source[6]) do
            for _,id in ipairs(cap[3]) do join(a,owner[p.nodes[id].state]) end
        end
    end
    for _,bar in ipairs(p.activeDynamic or {}) do
        local a=owner[bar.ownerA]
        join(a,owner[bar.ownerB])
        for _,point in ipairs(bar.hits) do join(a,owner[point.state]) end
    end
    local groups,byRoot={},{}
    for i,states in ipairs(p.chains) do
        local index=root(i)
        local group=byRoot[index]
        if not group then
            group={chains={},links={}}
            groups[#groups+1]=group
            byRoot[index]=group
        end
        group.chains[#group.chains+1]=states
        states.chain=p.order[i]
        states.pointContacts=not states.chain.segment_count or states.chain.segment_count==0
        for _,mask in ipairs(states.groups) do
            local col=p.def.cols[mask.collider]
            if col[10]==2 or col[11] then states.pointContacts=false end
        end
        for _,joint in ipairs(states.chain.j) do
            if joint[11] then states.pointContacts=false end
        end
        -- Segment contacts can keep a swept witness. Let the general revisit
        -- logic consume those revisions even for a stationary pair.
        if not states.pointContacts then group.feedback=true end
    end
    for _,row in ipairs(p.links) do
        local group=byRoot[root(owner[row.a])]
        group.links[#group.links+1]=row
        if row.edges then row.a.stripOutput,row.b.stripOutput=true,true end
    end
    for _,bar in ipairs(p.activeDynamic or {}) do
        local group=byRoot[root(owner[bar.ownerA])]
        group.feedback,group.hasCapsules=true,true
    end
    p.islands=groups
end

-- A bridge can feed a correction through both endpoint chains into another
-- receiver, or through a single owner into multiple receiver chains.
local function spansChains(bar)
    local a,b=bar.ownerA.dynamicChain,bar.ownerB.dynamicChain
    for i=1,#bar.hits do
        local chain=bar.hits[i].state.dynamicChain
        if chain~=a and chain~=b then
            if b~=a then return true end
            b=chain
        end
    end
    return false
end

local function dynamicPassLimit(p)
    local rounds=p.frameRounds or 2
    -- A fixed/display pair may have just one visit apiece. Compound the
    -- remaining error twice, keeping each authored displacement limit.
    -- Only the instance rows change. Restore them on a full two-pass tick.
    if p.links and rounds~=(p.linkRounds or 2) then
        for _,row in ipairs(p.links) do
            local strength=row.source[3]
            row.strength=rounds==1 and strength>0 and strength<1 and strength*(2-strength) or strength
        end
        p.linkRounds=rounds
    end
    return rounds
end

-- A sub-threshold projection still updates particle history and strip twist.
-- Save the last *completed* fit separately so the visible translations and
-- fallback rotations stay exactly those of the previous complete pass.
local function solveIslands(p,poses,over,reset)
    if not p.islands then bindIslands(p) end
    local groups=p.islands
    for g=1,#groups do
        local group=groups[g]
        group.sleeping=false
        for _,states in ipairs(group.chains) do
            states.stable=false
        end
    end
    p.provisional=nil
    local fitted,partial=false,false
    local passes=dynamicPassLimit(p)
    for pass=1,passes do
        local residual=0
        for g=1,#groups do
            local group=groups[g]
            if not group.sleeping then
                local peak=0
                for i=1,#group.links do
                    local row=group.links[i]
                    local moved=linkProjection(row,poses)
                    if moved>peak then peak=moved end
                    for _,cap in ipairs(row.source[6]) do
                        local a,b=row.a[cap[1]],row.b[cap[1]]
                        peak=max(peak,capsuleContacts(p,a,b,cap[2],a,b,cap[3]))
                    end
                end
                group.peak=peak
                if peak>residual then residual=peak end
            end
        end
        local contact=0
        if p.dynamic then
            contact=projectDynamic(p,over,pass==1 and not reset and sweptImpact)
            residual=max(residual,contact)
        end
        if residual<1e-6 then
            partial=true
            break
        end
        fitted=true
        for g=1,#groups do
            local group=groups[g]
            if not group.sleeping then
                local quiet=group.peak==0 and not group.feedback
                local stable=quiet
                for i=1,#group.chains do
                    local states=group.chains[i]
                    if not states.stable or not quiet then
                        states.dynamicDirty=nil
                        local ch=states.chain
                        local changed,pushed,inside
                        if states.pointContacts then
                            changed,inside=fitPoints(states,over)
                            if #states.groups>0 then pushed=revisitPoints(ch,states,p,inside) end
                        else
                            fitChain(ch,states,2)
                            resolveEdges(ch,states,p,reset,true)
                            changed=true
                        end
                        states.stable=not changed and not pushed and not states.unchecked
                        if not states.stable then stable=false end
                        if pass<passes and (pushed or not states.pointContacts) then
                            for j=ch.root_swing and 1 or 2,#states do
                                local k=states[j]
                                local out=over[k.node]
                                out[1],out[2],out[3]=k[1],k[2],k[3]
                            end
                        end
                    end
                end
                group.sleeping=stable
            end
        end
        if pass>=passes then break end
        if p.offsetRows then
            if p.offsetRows.owners then
                for _,n in ipairs(p.offsetRows.owners) do
                    writeOverrides(p.order[n],p.chains[n],poses,over)
                end
            end
            if #p.offsetRows>0 then stripFrames(p,poses,over,true,p.offsetRows) end
        end
    end
    local positions=p.stream and not p.display and not reset
    -- A first sub-threshold visit changes history only. Deferred display
    -- rotations must still be computed from the last complete positions.
    -- Offset groups also need their strip rotations on the fixed clock.
    -- Publish directly, including a local swing for each collapsed width.
    if fitted and (p.offsetRows or p.stream and p.display) and not reset and not partial
        and #p.stripRows>0 then
        stripFrames(p,poses,over,true)
        for n,ch in ipairs(p.order) do
            if not p.chains[n].stripOutput then writeOverrides(ch,p.chains[n],poses,over) end
        end
        rememberDynamic(p,over)
        return
    end
    if fitted or (p.stream and p.display and not reset) then
        local moved=false
        for n,ch in ipairs(p.order) do
            local states=p.chains[n]
            local first=ch.root_swing and 1 or 2
            if partial then
                for i=first,#states do
                    local k=states[i]
                    local out=over[k.node]
                    if k[1]~=out[1] or k[2]~=out[2] or k[3]~=out[3] then moved=true end
                    k.savedX,k.savedY,k.savedZ=k[1],k[2],k[3]
                    k[1],k[2],k[3]=out[1],out[2],out[3]
                end
            end
            writeOverrides(ch,states,poses,over,positions)
        end
        if partial then
            -- If the final tiny correction collapses a width, keep the twist
            -- of the last full fit, just like the sequential offset solver.
            if moved and p.offsetRows then stripFrames(p,poses,over) end
            for n,ch in ipairs(p.order) do
                local states=p.chains[n]
                for i=ch.root_swing and 1 or 2,#states do
                    local k=states[i]
                    k[1],k[2],k[3]=k.savedX,k.savedY,k.savedZ
                end
            end
        end
    end
    if not positions then stripFrames(p,poses,over) end
    rememberDynamic(p,over)
end

-- A unit can contain only part of another unit's garment. Number chains by
-- first use in the projection program, independent of SDK storage order.
-- Never reorder the constraints themselves: their execution order matters.
-- The short string is just a bucket key. Compare the entire joint program
-- and the actual driven frames before borrowing any output.
local function componentSignature(g,names)
    if not g.stream or g.dynamic or g.live or #g.links==0 then return end
    local chains,order,index,signature={},{},{},{}
    local function include(states)
        if not index[states] then
            chains[#chains+1]=states
            index[states]=#chains
        end
    end
    for _,row in ipairs(g.links) do
        if #row.source[6]>0 then return end
        include(row.a)
        include(row.b)
    end
    for n,states in ipairs(g.chains) do
        -- Sweep witnesses, contacts and attachments own additional history.
        if #states.groups>0 then return end
        include(states)
        order[index[states]]=g.order[n]
    end
    local particles,writable={},{}
    for n,states in ipairs(chains) do
        for i=1,#states do
            local name=names[states[i].node]
            if not name then return end
            signature[#signature+1]=#name..'/'..name
            particles[#particles+1]=states[i]
            writable[#particles]=i>1 or order[n].root_swing
        end
        signature[#signature+1]=';'
    end
    for _,row in ipairs(g.links) do
        signature[#signature+1]=index[row.a]..'/'..index[row.b]..';'
    end
    g.snapshotChains,g.snapshotOrder=chains,order
    g.particles,g.writable=particles,writable
    return table.concat(signature)
end

local function equalSettings(a,b,omit)
    if a==b then return true end
    if type(a)~='table' or type(b)~='table' then return false end
    for k,v in pairs(a) do
        if k~=omit and not equalSettings(v,b[k]) then return false end
    end
    for k in pairs(b) do
        if k~=omit and a[k]==nil then return false end
    end
    return true
end

local function equalProgram(a,b)
    if a.direct~=b.direct or a.display~=b.display then return false end
    if a.linkSchedule~=b.linkSchedule or a.guided~=b.guided or a.fixed~=b.fixed then return false end
    for n,ch in ipairs(a.snapshotOrder) do
        local other=b.snapshotOrder[n]
        if (a.snapshotChains[n].garmentFrames~=nil)~=(b.snapshotChains[n].garmentFrames~=nil) then return false end
        if not equalSettings(ch,other,'j') then return false end
        for i,j in ipairs(ch.j) do
            if not equalSettings(j,other.j[i],1) then return false end
        end
    end
    for n,row in ipairs(a.links) do
        local x,y=row.source,b.links[n].source
        for i=3,5 do if x[i]~=y[i] then return false end end
    end
    return true
end

-- When a part leaves the actor for one frame, the two clocks lose their
-- shared history token. Retain the exact inputs to the next integration so
-- identical trajectories can rejoin. Never infer equality from poses alone.
local function priorSample(g,tick)
    local samples=g.prior or {}
    g.prior=samples
    local prior=samples[tick] or {}
    samples[tick]=prior
    local particles,display,n=g.particles,g.display,0
    for i=1,#particles do
        local k=particles[i]
        prior[n+1],prior[n+2],prior[n+3]=k[1],k[2],k[3]
        if display then
            prior[n+4],prior[n+5],prior[n+6]=k.requestX,k.requestY,k.requestZ
            n=n+6
        else
            prior[n+4],prior[n+5],prior[n+6]=k[7],k[8],k[9]
            prior[n+7],prior[n+8],prior[n+9]=k.vx,k.vy,k.vz
            n=n+9
        end
    end
    return prior
end

local function sameFrames(g,targets,over,entry)
    if entry.rounds~=g.frameRounds then return false end
    local peer=entry.group
    if g.peer~=peer.programId then
        if not equalProgram(g,peer) then return false end
        g.peer=peer.programId
    end
    local prior=entry.prior
    if g.history and g.history==entry.before then prior=nil end
    local particles,other,frames=g.particles,entry.particles,entry.targets
    local display,offset=g.display,0
    for i=1,#particles do
        local k,state=particles[i],other[i]
        if prior then
            if k[1]~=prior[offset+1] or k[2]~=prior[offset+2] or k[3]~=prior[offset+3] then return false end
            if display then
                if k.requestX~=prior[offset+4] or k.requestY~=prior[offset+5] or k.requestZ~=prior[offset+6] then
                    return false
                end
                offset=offset+6
            else
                if k[7]~=prior[offset+4] or k[8]~=prior[offset+5] or k[9]~=prior[offset+6]
                    or k.vx~=prior[offset+7] or k.vy~=prior[offset+8] or k.vz~=prior[offset+9] then
                    return false
                end
                offset=offset+9
            end
        end
        local a,b=targets[k.node],frames[state.node]
        if a~=b and (a[1]~=b[1] or a[2]~=b[2] or a[3]~=b[3] or a[4]~=b[4]
            or a[5]~=b[5] or a[6]~=b[6] or a[7]~=b[7]) then return false end
        if display then
            local request=over[k.node] or a
            if request[1]~=state.requestX or request[2]~=state.requestY or request[3]~=state.requestZ then
                return false
            end
        end
    end
    return true
end

-- Carry the actual Verlet history across a split, not a pointer to another
-- unit's scratch buffer. Edge axes are rebuilt from the next input sample.
local function adoptComponent(g,over,entry)
    local particles,other,outputs=g.particles,entry.particles,entry.over
    local writable,display=g.writable,g.display
    for i=1,#particles do
        local k,src=particles[i],other[i]
        k[1],k[2],k[3]=src[1],src[2],src[3]
        if display then
            k.requestX,k.requestY,k.requestZ=src.requestX,src.requestY,src.requestZ
        else
            k[7],k[8],k[9]=src[7],src[8],src[9]
            k.vx,k.vy,k.vz=src.vx,src.vy,src.vz
        end
        if over and outputs and writable[i] then
            local dst,out=over[k.node],outputs[src.node]
            dst[1],dst[2],dst[3]=out[1],out[2],out[3]
            dst[4],dst[5],dst[6],dst[7]=out[4],out[5],out[6],out[7]
        end
    end
end

-- A complete independent view can also reuse the final local transforms.
-- Require the real parent edges, including the external frame of each root.
-- Attached chains and passive helpers keep their own output hierarchy.
local function outputMap(p,g)
    if not p.allStream or #g.chains~=#p.chains or p.def.nested then return end
    local parents,indices={},{}
    for _,b in ipairs(p.def.localBones) do
        if b[7] then return end
        parents[b[1]]=b[2]
    end
    local count=0
    for _,ch in ipairs(g.order) do
        if ch.attach or ch.root_swing then return end
        for i=2,#ch.j do
            if parents[ch.j[i][1][1]]~=ch.j[i-1][1][1] then return end
            count=count+1
        end
    end
    if count~=#p.def.localBones then return end
    for i,state in ipairs(g.particles) do
        if g.writable[i] then indices[state.node]=i end
    end
    return indices
end

local generation=0
local function borrowComponents(p,targets,over,reset)
    local bucket=p.bucket
    if bucket and not p.borrowable then
        local names={}
        for _,row in ipairs(p.def.guards or {}) do names[row[1]]=row[2] end
        for _,b in ipairs(p.def.localBones) do names[b[1]]=b[6] end
        p.borrowable={}
        for _,g in ipairs(p.schedules) do
            g.signature=componentSignature(g,names)
            if g.signature then
                g.programId={}
                g.fixed=p.def.fixed_dt or 1/60
                p.borrowable[#p.borrowable+1]=g
                if #p.schedules==1 and p.allStream and #g.chains==#p.chains then
                    p.whole=g
                    if p.display then g.outputMap=outputMap(p,g) end
                end
            end
        end
    end
    p.bucket=nil
    if not p.borrowable then return end
    for _,g in ipairs(p.borrowable) do
        g.frameRounds=p.frameRounds
        local before=g.history
        local entry=bucket and bucket[g.signature]
        g.record,g.replay=nil,nil
        while entry do
            if sameFrames(g,targets,over,entry) then break end
            entry=bucket[entry]
        end
        local reuse=entry~=nil
        if entry then
            adoptComponent(g,over,entry)
            if g.outputMap and entry.group.outputMap and not reset then
                if entry.group.published==entry.history then g.replay=entry.group.writes end
            end
            g.history=entry.history
        else
            g.history=nil
            if bucket then
                generation=generation+1
                g.history=generation
                local tick=p.saveTick or 0
                local prior=not reset and priorSample(g,tick)
                local records=g.records or {}
                g.records=records
                local record=records[tick] or {group=g}
                records[tick]=record
                record.particles,record.targets=g.particles,targets
                record.over=(reset or g.display or not g.direct) and over
                record.history,record.before=generation,before
                record.bucket,record.rounds,record.prior=bucket,p.frameRounds,prior
                g.record=record
            end
        end
        g.borrowed=reuse
        for _,states in ipairs(g.chains) do states.borrowed=reuse end
    end
end

-- Interpolated targets and world overrides are reused by the next tick.
-- Store only the compact particle rows of intermediate shared components.
local function saveComponent(g,tick)
    local record=g.record
    if not record then return end
    g.record=nil
    -- Never offer unprojected state, even to another matching group in this unit.
    local bucket=record.bucket
    record.bucket=nil
    -- The collision chain belongs to this tick, not to a long-lived part.
    bucket[record]=bucket[g.signature]
    bucket[g.signature]=record
    if not tick then return end
    local pool=g.pool or {}
    g.pool=pool
    local slot=pool[tick]
    if not slot then
        slot={particles={},targets={},over={}}
        pool[tick]=slot
        for i,state in ipairs(g.particles) do
            slot.particles[i]={node=state.node}
            slot.targets[state.node],slot.over[state.node]={},{}
        end
    end
    for i,state in ipairs(g.particles) do
        local id,k=state.node,slot.particles[i]
        k[1],k[2],k[3]=state[1],state[2],state[3]
        k[7],k[8],k[9]=state[7],state[8],state[9]
        k.vx,k.vy,k.vz=state.vx,state.vy,state.vz
        local target,src=slot.targets[id],record.targets[id]
        local out,row=slot.over[id],record.over and record.over[id]
        for j=1,7 do target[j]=src[j] end
        if row then for j=1,7 do out[j]=row[j] end end
    end
    record.particles,record.targets,record.over=slot.particles,slot.targets,record.over and slot.over
end

-- On a regular aligned tick, identical independent views need just one
-- root-space conversion and one display pass. Keep private Verlet and output
-- histories so the very next tick can split, change actor or interpolate.
function M.followView(s,pose,scope)
    local fixed,shown=s.sim.profiles[1],s.display.profiles[1]
    local g,view=fixed.whole,shown.whole
    if not (view and view.outputMap and g and g.history and view.history) then return end
    local leader=scope.completed and scope.completed[g.signature]
    if not leader then return end
    local a,b=leader.sim.profiles[1].whole,leader.display.profiles[1].whole
    if g.peer~=a.programId or view.peer~=b.programId or b.published~=b.history then return end
    local saved,visible=a.records[0],b.records[0]
    if saved.before~=g.history or visible.before~=view.history then return end
    if not s.garment.sameTargets(fixed,pose,leader.sim.profiles[1],leader.previous) then return end
    -- The most recent fixed anchor is the base of display interpolation.
    -- Equal particles alone do not certify it after a split between clocks.
    local src,dst=a.particles,g.particles
    local prior,other=s.current,leader.prior
    if s.copiedAnchor~=saved.before then
        for i=1,#dst do
            if g.writable[i] then
                local x,y=prior[dst[i].node],other[src[i].node]
                if x[1]~=y[1] or x[2]~=y[2] or x[3]~=y[3] then return end
            end
        end
    end
    s.copiedAnchor=saved.history
    local current=s.older or {}
    for i=1,#dst do
        if g.writable[i] then
            local id=dst[i].node
            local x,y=current[id] or {},leader.current[src[i].node]
            x[1],x[2],x[3],x[4]=y[1],y[2],y[3],nil
            current[id]=x
        end
    end
    s.older,s.prior,s.current=s.prior,prior,current
    adoptComponent(g,nil,saved)
    adoptComponent(view,nil,visible)
    fixed.targets,shown.targets=nil,nil
    g.history,view.history=saved.history,visible.history
    view.replay=b.writes
    s.previous,s.lastFixed,s.nearTick=pose,pose,true
    return true
end

function M.componentTick(obj,scope,tick,intermediate)
    local p=obj.profiles[1]
    if not p.schedules then return end
    local bucket
    if scope and scope.components and not obj.live then
        bucket=scope[-tick-1]
        if not bucket then bucket={};scope[-tick-1]=bucket end
    end
    p.bucket=bucket
    p.saveTick=intermediate and bucket and tick
end

-- Only compliant strips use compounded gains. Other constraints use the
-- ordinary two passes at their authored strength, with contact feedback.
local function compliantStrips(def)
    if not def.links or def.nested then return false end
    for _,link in ipairs(def.links) do
        if not link[5] or #link[6]>0 then return false end
        -- Unequal rows use the shared sampled grid on the general two-pass path.
        if #def.chains[link[1]].j~=#def.chains[link[2]].j then return false end
        -- Two free joints can flip between contact branches in a squeeze.
        -- A gain below 1e-5 is already sub-micrometre on a 10 cm error.
        -- Above 25%, four compounded passes already reach the gain cap.
        if #def.chains[link[1]].j<=3 or link[4]<=1e-6 or link[3]<=1e-5 or link[3]>.25 then
            return false
        end
    end
    return true
end

-- A short guided strip can test a small list directly. Only external body
-- shapes and independently sampled, non-root strip joints may be read here.
-- Larger lists retain the persistent neighbourhoods of the general solver.
local function compactCapsules(def)
    if not def.dynamic or #def.dynamic==0 then return false end
    local strip={}
    local function include(chain)
        if (chain.segment_count or 0)>0 then return false end
        for i=2,#chain.j do
            local joint=chain.j[i]
            if joint[11] then return false end
            strip[joint[1][1]]=true
        end
        return true
    end
    if def.links then
        for _,link in ipairs(def.links) do
            if not include(def.chains[link[1]]) or not include(def.chains[link[2]]) then return false end
        end
    else
        for _,chain in ipairs(def.chains) do
            if not include(chain) then return false end
        end
    end
    for _,bar in ipairs(def.dynamic) do
        local c=def.cols[bar[1]]
        if c[10]~=1 or c[11] or bar[4] or c[1]==c[2] or not strip[c[1]] or not strip[c[2]] then return false end
        if #bar[2]==0 or #bar[2]>16 then return false end
        if not bar[3] or #bar[3]==0 or #bar[3]>4 then return false end
        for _,id in ipairs(bar[2]) do
            if not strip[id] then return false end
        end
        for _,id in ipairs(bar[3]) do
            local body=def.cols[id]
            if body[10]==2 or body[11] then return false end
        end
        for i=3,6,3 do
            local x,y,z=c[i],c[i+1],c[i+2]
            if x*x+y*y+z*z>1e-12 then return false end
        end
    end
    return true
end

-- On the first projection a joint follows its outgoing edge, except at the
-- tip, where it shares the final edge's swing. Later passes use strip twist.
local function startCapsuleFrames(rows,poses,over)
    for i=1,#rows do
        local row=rows[i]
        local a,b=row[1],row[2]
        if a.dynamicIndex==#a.dynamicChain then a,b=b,a end
        local f=b.animation or b
        local ax,ay,az=f.ux,f.uy,f.uz
        local x,y,z=direction(b[1]-a[1],b[2]-a[2],b[3]-a[3],ax,ay,az)
        local u,v,w,r=swing(ax,ay,az,x,y,z)
        local id=row[5]
        multiply(over[id],u,v,w,r,poses[id])
    end
end

-- Preserve authored hit order. An impulse can move both endpoints and
-- bring a previously distant particle inside, so renew the axis on contact.
local function projectStripCapsules(p,over,sweep)
    local peak=0
    local active=p.activeDynamic
    for n=1,#active do
        local bar=active[n]
        local a,b=bar.a,bar.b
        -- Only the tiny rotated offsets are constant across refits.
        -- Read both owners again after every Gauss-Seidel correction.
        if sweep or bar.atJoints then
            dynamicEndpoints(bar,over,a,b)
            if not bar.atJoints then
                local u,v=bar.ownerA,bar.ownerB
                bar.ax,bar.ay,bar.az=a[1]-u[1],a[2]-u[2],a[3]-u[3]
                bar.bx,bar.by,bar.bz=b[1]-v[1],b[2]-v[2],b[3]-v[3]
            end
        else
            local u,v=bar.ownerA,bar.ownerB
            a[1],a[2],a[3]=u[1]+bar.ax,u[2]+bar.ay,u[3]+bar.az
            b[1],b[2],b[3]=v[1]+bar.bx,v[2]+bar.by,v[3]+bar.bz
        end
        local pushed=projectOuterParticles(bar,p,true,sweep)
        if pushed>peak then peak=pushed end
        for i=1,#bar.bodies do
            local id=bar.bodies[i]
            local delta=dynamicBody(bar,p.cols[id],p.oldCols[id],sweep,bar.witnesses[id])
            if delta>peak then peak=delta end
        end
    end
    return peak
end

-- Sampling a guided forest in one pass requires external roots and
-- drivers. Only the capsule attachments can read provisional rotations.
function M.canSampleStrips(def)
    if def.links then
        if not compliantStrips(def) then return false end
    elseif def.nested or not def.dynamic then
        return false
    end
    local external,bones,owned,required={},{},{},{}
    for _,id in ipairs(def.sources) do external[id]=true end
    for _,bone in ipairs(def.localBones) do
        local id,parent=bone[1],bone[2]
        if bone[7] or external[id] or bones[id] or not (external[parent] or bones[parent]) then return false end
        if external[parent] then required[parent]=true end
        bones[id]=parent
    end
    for _,rule in ipairs(def.rules) do
        if external[rule.target] then return false end
        for _,input in ipairs(rule.inputs) do
            required[input[1]],required[input[2]]=true,true
            if not external[input[1]] or not external[input[2]] then return false end
        end
    end
    local function animated(index)
        local c=def.cols[index]
        required[c[1]]=true
        if c[10]==1 then required[c[2]]=true end
        return external[c[1]] and (c[10]~=1 or external[c[2]])
    end
    for _,ch in ipairs(def.chains) do
        local parent=ch.j[1][1][1]
        required[parent]=true
        if ch.attach or ch.root_swing or not external[parent] then return false end
        for i=2,#ch.j do
            local j=ch.j[i]
            local node=j[1][1]
            if owned[node] or bones[node]~=parent then return false end
            for _,index in ipairs(j[7]) do
                if not animated(index) then return false end
            end
            owned[node]=true
            parent=node
        end
    end
    for node in pairs(bones) do
        if not owned[node] then return false end
    end
    local compact=compactCapsules(def)
    if not compact and not def.links then return false end
    for _,bar in ipairs(def.dynamic or {}) do
        local c=def.cols[bar[1]]
        if not compact then
            if c[10]==2 or c[3]~=0 or c[4]~=0 or c[5]~=0 then return false end
            if c[10]==1 and (c[6]~=0 or c[7]~=0 or c[8]~=0) then return false end
        end
        if bar[4] then required[bar[4][1]]=true end
        if bar[4] and not external[bar[4][1]] then return false end
        for _,index in ipairs(bar[3] or {}) do
            if not animated(index) then return false end
        end
    end
    return true,compact,required
end

-- A common sampler does not imply a common teleport or simulation clock.
-- Keep histories together exactly where a pose or contact is shared.
function M.contactViews(def,unit)
    if not (def.dynamic or def.links) then return end
    return poseViews(def,false,false,unit)
end

-- Combine the attenuation of sixteen small corrections into fewer passes.
-- The cap keeps adjacent edges from overcorrecting a shared point. A reset
-- uses the authored strengths, also with at most two link projections.
local function prepareStrips(p)
    if not p.islands then bindIslands(p) end
    local movable,links={},{}
    if p.compact then
        -- Bound the convergence tolerance for small authored capsules.
        p.capsuleStop=p.dynamicOnly and not p.display and .0007 or .0014
        for _,bar in ipairs(p.activeDynamic) do
            p.capsuleStop=min(p.capsuleStop,bar.shape[9]*.05)
            local a,b=bar.ownerA.dynamicChain,bar.ownerB.dynamicChain
            for _,row in ipairs(p.links) do
                if (row.a==a and row.b==b) or (row.a==b and row.b==a) then
                    row.refine=not p.display
                end
            end
        end
    end
    -- Keep one display visit for short independent strips. The fixed
    -- clock and all other linked components get at most two visits.
    p.movable,p.relaxation=movable,links
    p.stripPasses=0
    for _,group in ipairs(p.islands) do
        if #group.links>0 or group.feedback then
            local longest=0
            for _,states in ipairs(group.chains) do
                movable[#movable+1]=states
                longest=max(longest,#states)
            end
            if #group.links>0 then
                -- Independent short strips have no projection feeding back
                -- through a bar or a segment. Compound their position gain,
                -- retaining a separate contact solve on the display clock.
                local simple=p.guided and not p.dynamic and not group.feedback and longest<=6
                local passes=simple and p.display and 1 or 2
                local coupled=p.compact and group.hasCapsules
                for _,row in ipairs(group.links) do
                    -- A capsule feeds its displacement back into the link
                    -- spanning its owners. Relax this link in smaller steps
                    -- so the sweep stays on the incoming side of a limb.
                    if coupled and not row.refine then
                        row.passes=1
                        local gain=2*(1-(1-row.source[3]/2)^16)
                        row.combined=min(.96,gain)
                        if p.display then
                            local widths={}
                            for i=1,#row.edges,3 do widths[#widths+1]=row.edges[i] end
                            row.width={edges=widths,limit=row.limit,strength=min(1,gain)}
                        end
                    else
                        row.passes=passes
                        row.combined=min(simple and .9 or .68,1-(1-row.source[3])^(16/row.passes))
                    end
                    p.stripPasses=max(p.stripPasses,row.passes)
                    row.a.strip,row.b.strip=true,true
                    links[#links+1]=row
                end
            end
        end
    end
end

local function solveStrips(p,poses,over,positionsOnly)
    if not p.movable then prepareStrips(p) end
    local links,movable=p.relaxation,p.movable
    local rounds=dynamicPassLimit(p)
    local passes=min(rounds,p.stripPasses)
    -- Stop on the applied correction. The first visit always sweeps the
    -- entire step and the dirty suffixes are fitted even on the last pass.
    local stop=p.capsuleStop
    local compact=p.compact
    local rows=compact and p.offsetRows
    if compact then
        p.projectingStrips=true
        if rows then startCapsuleFrames(rows,poses,over) end
    end
    for pass=1,rounds do
        local peak=0
        local more=false
        if pass<=passes then
            for i=1,#links do
                local row=links[i]
                if pass<=row.passes and (pass==1 or not row.settled) then
                    local gain=row.combined
                    local last=row.passes
                    if rounds==1 and last>1 then
                        gain=min(.9,gain*(2-gain))
                        last=1
                    end
                    local residual=linkProjection(row,poses,gain)
                    if row.refine then row.settled=residual<=.0015 end
                    if compact and not row.settled and pass<last then more=true end
                    if residual>0 then
                        row.a.linkMoved,row.b.linkMoved=last,last
                        if residual>peak then peak=residual end
                    end
                end
            end
        end
        -- Bars still get a swept first visit and their own convergence budget.
        -- Only their dirty suffixes continue after strip relaxation finishes.
        local dynamic=0
        if compact then
            dynamic=projectStripCapsules(p,over,pass==1 and sweptImpact)
            -- Restore visible widths on contact without repeating the
            -- diagonal constraints against the capsule correction.
            if p.display and pass<rounds and dynamic>stop then
                for i=1,#links do
                    local row=links[i]
                    if row.width and linkProjection(row.width,poses)>0 then
                        row.a.linkMoved,row.b.linkMoved=pass,pass
                    end
                end
            end
        elseif p.dynamic then
            dynamic=projectDynamic(p,over,pass==1 and sweptImpact)
        end
        if peak==0 and dynamic==0 then break end
        for i=1,#movable do
            local states=movable[i]
            if states.linkMoved or states.dynamicDirty then
                local ch=states.chain
                local first=states.linkMoved and 2 or max(2,states.dynamicDirty)
                if states.pointContacts then
                    local inside
                    if first==2 then
                        local _,checked=fitPoints(states)
                        inside=checked
                    else
                        fitChain(ch,states,first)
                    end
                    if #states.groups>0 then
                        -- Finish only contacts that are still pushing on the
                        -- last strip projection. No extra whole-chain sweep.
                        revisitPoints(ch,states,p,inside,first)
                    end
                else
                    fitChain(ch,states,first)
                    resolveEdges(ch,states,p,false,true)
                end
                states.linkMoved,states.dynamicDirty=nil,nil
            end
        end
        if compact then
            if not more and dynamic<=stop then break end
        else
            if (peak<1e-6 or (pass>=passes and p.live)) and dynamic<1e-5 then break end
            if pass>=passes and not p.dynamic then break end
        end
    end
    if compact then
        p.projectingStrips=nil
        -- Hold the swept offset in the inner loop, never the endpoints.
        -- A rotation can move these offsets by at most two micrometres.
        -- Reconstruct twist for the final history on both clocks.
        if positionsOnly and rows and p.dynamicOnly then
            startCapsuleFrames(rows,poses,over)
        elseif positionsOnly and rows then
            stripFrames(p,poses,over,true,rows)
        end
    end
    if not positionsOnly then
        -- A strip row writes its own swing when the width collapses.
        for n=1,#p.chains do
            local states=p.chains[n]
            if not states.strip then writeOverrides(p.order[n],states,poses,over) end
        end
        if not p.dynamicOnly then stripFrames(p,poses,over,true) end
    end
    rememberDynamic(p,over)
end

local function prepareGuidedLinks(obj,p,targets,fixed)
    if p.dynamicOnly then
        if not p.compact then
            p.compact,p.links=true,{}
            -- Unlinked capsules use the outgoing swing, with the last
            -- segment shared by the tip. No width frame exists here.
            if p.dynamicRotation then
                p.offsetRows={}
                local seen={}
                for _,bar in ipairs(p.dynamic) do
                    if not bar.atJoints then
                        for _,owner in ipairs({bar.ownerA,bar.ownerB}) do
                            if owner.rotationReaders and not seen[owner] then
                                local chain,index=owner.dynamicChain,owner.dynamicIndex
                                local peer=chain[index<#chain and index+1 or index-1]
                                p.offsetRows[#p.offsetRows+1]={owner,peer,nil,nil,owner.node}
                                seen[owner]=true
                            end
                        end
                    end
                end
            end
        end
        return
    end
    p.guided=true
    prepareLinks(p,targets,fixed)
    if obj.garment.compact and not p.compact then
        p.compact=true
        if p.dynamicRotation then p.offsetRows=assert(offsetStripRows(p)) end
    end
end

-- Small point masks cost less to scan than to rebuild a swept box
-- hierarchy. Reuse this clock's complete mask in authored order. Never
-- prune the terminal list for links, which can move every point.
local function resolveStripPoints(ch,states,p,reset)
    if #states.groups==0 then return end
    if reset then
        states.pointList=nil
        return resolveEdges(ch,states,p,true)
    end
    local points=states.pointList
    if points==nil and not states.contactGroups then
        return resolveEdges(ch,states,p,false,false,not p.display)
    end
    if points==nil then
        points=false
        if (ch.segment_count or 0)==0 then
            points={}
            for i,group in ipairs(states.groups) do
                local layout=states.contactGroups[i]
                local c=p.cols[group.collider]
                if not layout or c.inside or c[9]==2 then points=false;break end
                for _,pair in ipairs(layout) do
                    if pair.useEdge or ch.j[pair.node][11] or #points>=24 then points=false;break end
                    points[#points+1]=pair
                end
                if not points then break end
            end
        end
        -- A capsule refit can start midway down a chain. Pre-bind the
        -- ordered suffix masks once, without discarding a pending impact.
        if points then
            points.suffix={}
            for first=3,#states do
                local suffix={}
                for _,pair in ipairs(points) do
                    if pair.node>=first then suffix[#suffix+1]=pair end
                end
                points.suffix[first]=suffix
            end
        end
        states.pointList=points
    end
    if not points then
        return resolveEdges(ch,states,p,false,false,not p.display)
    end
    states.tick=states.tick+1
    local pending=false
    for i=1,#points do
        local pair=points[i]
        local b,r,c=pair.b,pair.rB,p.cols[pair.collider]
        local prior,box=b.before,c.bounds
        pair.tick,pair.body=states.tick,c
        pair.pointV,pair.plane,pair.tipRevision=nil,nil,nil
        -- Use the full curved body sweep, including the prior sample.
        if (b[3]+r>=box[3] or prior[3]+r>=box[3]) and (b[3]-r<=box[6] or prior[3]-r<=box[6])
            and (b[1]+r>=box[1] or prior[1]+r>=box[1]) and (b[1]-r<=box[4] or prior[1]-r<=box[4])
            and (b[2]+r>=box[2] or prior[2]+r>=box[2]) and (b[2]-r<=box[5] or prior[2]-r<=box[5]) then
            local hit,v,x,y,z=sweptImpact(prior,prior,b,b,p.oldCols[pair.collider],c,r,r,nil,pair)
            if hit then pair.pointV,pair.px,pair.py,pair.pz=v,x,y,z end
            if hit or (pair.tipRevision and pair.tipGap < -1e-7) then pending=true end
        end
    end
    -- The sweep already measured every candidate at this pose. A
    -- later link or capsule push still revisits the entire point list.
    points.clear=not pending
    if pending then revisitPoints(ch,states,p,false) end
end

-- Build the guided pose once for both clocks. The fixed pass needs
-- provisional rotations only for the offset capsule attachments.
local function directStep(obj,raw,reset,fitGroups)
    local p=obj.profiles[1]
    local targets=obj.garment.targets(raw,p)
    p.targets=targets
    if p.bucket or p.borrowable then
        borrowComponents(p,targets,obj.overrides,reset)
        if p.directGroup.borrowed then return reset and obj.overrides or obj.direct end
    end
    collider_points(p,raw)
    for n=1,#p.chains do
        local ch,states=p.order[n],p.chains[n]
        states.garmentFrames=targets
        integrate(ch,states,targets,obj.overrides,reset)
        resolveStripPoints(ch,states,p,reset)
        if reset then writeOverrides(ch,states,targets,obj.overrides) end
    end
    prepareGuidedLinks(obj,p,targets)
    if reset then
        if p.dynamicOnly then fitGroups(p,targets,obj.overrides,true)
        else solveIslands(p,targets,obj.overrides,true) end
        for _,states in ipairs(p.chains) do states.dynamicDirty=nil end
    else
        solveStrips(p,targets,obj.overrides,not obj.live)
    end
    if p.directGroup and p.directGroup.record then saveComponent(p.directGroup,p.saveTick) end
    return (reset or obj.live) and obj.overrides or obj.direct
end

local function directDisplay(obj,raw,over,reset,sameSample,dt)
    local p=obj.profiles[1]
    local fixed=sameSample and sameSample.profiles[1]
    if reset then
        p.tailClock=nil
    elseif p.tails then
        p.tailClock=(p.tailClock or 0)+(dt or 1/60)
    end
    local targets=fixed and fixed.targets or obj.garment.targets(raw,p)
    if p.bucket or p.borrowable then
        borrowComponents(p,targets,over,reset)
        if p.directGroup.borrowed then return over end
    end
    -- Borrowing advances particles, not the fixed sampler's edge caches.
    if fixed and fixed.directGroup and fixed.directGroup.borrowed then fixed=nil end
    collider_points(p,raw,fixed)
    for n=1,#p.chains do
        local ch,states=p.order[n],p.chains[n]
        states.garmentFrames=targets
        if reset then states.pointList=nil end
        local base=fixed and fixed.chains[n]
        local bias=p.tails and tailWeight(p,states,ch,targets,dt,reset) or 0
        for j=1,#states do
            local k=states[j]
            remember(k)
            local shown=over[k.node] or raw[k.node]
            local x,y,z=shown[1],shown[2],shown[3]
            if j>1 and not reset then
                k[1]=x+(k[1]-k.requestX)/3
                k[2]=y+(k[2]-k.requestY)/3
                k[3]=z+(k[3]-k.requestZ)/3
                if bias>0 then
                    local goal=targets[k.node]
                    local w=bias*(j-1)
                    if j==#states then w=w*.5 end
                    k[1]=k[1]+(goal[1]-k[1])*w
                    k[2]=k[2]+(goal[2]-k[2])*w
                    k[3]=k[3]+(goal[3]-k[3])*w
                end
                k.animation=j<#states and base and base[j]
                if not k.animation then edgeFrame(k,ch.j[j],targets[states[j-1].node],targets[k.node]) end
            else
                k[1],k[2],k[3]=x,y,z
            end
            k.requestX,k.requestY,k.requestZ=x,y,z
        end
        if not reset then
            fitChain(ch,states,2)
            resolveStripPoints(ch,states,p,false)
        end
    end
    if not reset then
        prepareGuidedLinks(obj,p,targets,fixed)
        solveStrips(p,targets,over,false)
        if p.tails then recoverTails(p,targets,over,dt or 1/60) end
    else
        rememberDynamic(p,over)
    end
    if p.directGroup and p.directGroup.record then saveComponent(p.directGroup) end
    return over
end

-- The integration pass has already followed pose drivers and sampled the
-- current targets. Only live particle dependencies constrain this pass.
local function prepareSchedules(p,over)
    local components=linkComponents(p)
    local schedules={}
    local active={}
    for _,bar in ipairs(p.activeDynamic or {}) do active[bar]=true end
    for _,g in ipairs(components) do
        if #g.links>0 or g.bars then
            local links={}
            for i,row in ipairs(g.links) do links[i]=row.source end
            -- Keep authored chain numbers for the link metadata. Actual
            -- particles and output loops use this component's compact order.
            g.def={chains=p.def.chains,cols=p.def.cols,links=links,nested=g.nested}
            g.nodes,g.display,g.clockGuard=p.nodes,p.display,p.clockGuard

            if g.bars then
                g.dynamic,g.activeDynamic,g.dynamicWatch={},{},{}
                local watched={}
                for _,index in ipairs(g.bars) do
                    local bar=p.dynamic[index]
                    g.dynamic[#g.dynamic+1]=bar
                    if active[bar] then g.activeDynamic[#g.activeDynamic+1]=bar end
                    if not bar.atJoints then g.dynamicRotation=true end
                    for _,point in ipairs(bar.hits) do
                        local k=point.state
                        if k.watch and not watched[k] then
                            g.dynamicWatch[#g.dynamicWatch+1]=k
                            watched[k]=true
                        end
                    end
                end
            end
            g.linkSchedule=bindLinkSchedule(g,over)
            if g.linkSchedule=='islands' and not g.offsetRows and #g.links>0 and compliantStrips(g.def) then
                g.linkSchedule='strips'
                g.guided=p.garmentOrder and not g.dynamic
            end
            schedules[#schedules+1]=g
        end
    end
    return schedules,components
end

-- A contact profile owns a common clock, not a common integration mode.
-- A swept segment on a different island must not force these chains to
-- publish every provisional rotation. Keep the same position integrator,
-- contact history and display extrapolation on both paths.
function M.bindIndependent(s)
    local sim,display=s.sim,s.display
    -- Only a display solver with valid recovery sites needs a second clock.
    sim.profiles[1].tailRecovery=display.profiles[1].tails~=nil
    local p,q=sim.profiles[1],display.profiles[1]
    if not p.coupled then
        -- An isolated garment strand still uses its full display sample.
        if not s.garment then return end
        local swept=false
        for _,ch in ipairs(p.order) do
            if (ch.segment_count or 0)>0 then swept=true;break end
        end
        -- Pure-point garments may build independent targets once too. Keep
        -- their original continuous contact history and display correction.
        if not swept and not p.def.contactSubset then
            p.pointProfile,q.pointProfile=true,true
        end
    end
    if sim.direct then
        -- The direct sampler already owns a complete pose component. Keep
        -- its guided projection, sharing only the two completed samples.
        if s.def.links and not s.def.dynamic then
            for _,profile in ipairs({p,q}) do
                bindLinks(profile)
                profile.directGroup={direct=true,stream=true,display=profile.display,
                    chains=profile.chains,order=profile.order,links=profile.links}
                profile.schedules={profile.directGroup}
            end
        end
        return
    end
    local groups,views
    if p.coupled and (s.def.links or not p.dynamicOnly) then
        if s.def.links then
            bindLinks(p)
            bindLinks(q)
        else
            p.links,p.stripRows,q.links,q.stripRows={},{},{},{}
        end
        p.schedules,groups=prepareSchedules(p,sim.overrides)
        q.schedules,views=prepareSchedules(q,sim.overrides)
    else
        groups=linkComponents(p)
        views=linkComponents(q)
    end
    local bones,reader,external={},{},{}
    for _,id in ipairs(s.def.sources) do external[id]=true end
    for _,b in ipairs(s.def.localBones) do
        bones[b[1]]=b
        if b[7] then reader[b[1]]=true end
    end
    -- Keep the full parent path for consumers outside the particle graph.
    for _,rule in ipairs(s.def.rules) do
        for _,input in ipairs(rule.inputs) do
            reader[input[1]],reader[input[2]]=true,true
        end
    end
    for _,i in ipairs(p.colliders) do
        local c=s.def.cols[i]
        reader[c[1]],reader[c[2]]=true,true
    end
    for _,bar in ipairs(p.dynamic or {}) do
        if bar.facing then reader[bar.facing[1]]=true end
    end
    -- A legacy hierarchy can span components even without an authored
    -- attachment. Do not prune a parent still used to compose a live root.
    local owner={}
    for _,g in ipairs(groups) do
        for _,ch in ipairs(g.order) do
            -- Even within one constraint group a child can read a solved
            -- parent before projection. Track writers by chain, not group.
            if ch.attach then reader[ch.attach]=true end
            if not ch.root_swing then reader[ch.j[1][1][1]]=true end
            for j=ch.root_swing and 1 or 2,#ch.j do
                local id=ch.j[j][1][1]
                if owner[id] then reader[id]=true end
                owner[id]=ch
            end
        end
    end
    local inherited={}
    for i=#s.def.localBones,1,-1 do
        local b=s.def.localBones[i]
        if inherited[b[1]] or not owner[b[1]] or owner[b[1]]~=owner[b[2]] then
            inherited[b[2]]=true
        end
        if reader[b[1]] or not owner[b[1]] or owner[b[1]]~=owner[b[2]] then
            reader[b[2]]=true
        end
    end
    local function independent(ch)
        if ch.attach then return false end
        local publish=false
        local first=ch.root_swing and 1 or 2
        local parent=ch.j[1][1][1]
        if first==2 and not external[parent] then return false end
        for i=first,#ch.j do
            local id=ch.j[i][1][1]
            local b=bones[id]
            if not b or b[7] or inherited[id] then return false end
            if reader[id] then publish=true end
            if i==1 then
                if not external[b[2]] then return false end
            elseif b[2]~=parent then return false end
            if b[5] then
                for _,input in ipairs(s.def.rules[b[5]].inputs) do
                    if not external[input[1]] or not external[input[2]] then return false end
                end
            end
            parent=id
        end
        return true,publish
    end
    local nodes,count={},0
    local readers=false
    for i,g in ipairs(groups) do
        local positions=p.schedules and g.linkSchedule~='ordered' and not g.dynamicRotation
        local stream=positions
        for _,n in ipairs(g.indices) do
            local ch=p.order[n]
            local sampled,publish=independent(ch)
            if sampled then
                p.chains[n].stream,q.chains[n].stream=true,true
                if publish then
                    p.chains[n].publishDriven,q.chains[n].publishDriven=true,true
                    readers=true
                end
            end
            if not sampled or publish then stream=false end
        end
        -- Only the final frame publication has a component-wide dependency.
        -- Target construction stays independent even beside a live parent.
        g.stream,views[i].stream=stream,stream
        if stream then
            for _,row in ipairs(views[i].links) do
                if row.edges then row.a.stripOutput,row.b.stripOutput=true,true end
            end
        end
        for _,n in ipairs(g.indices) do
            local states,view=p.chains[n],q.chains[n]
            local ch=p.order[n]
            if states.stream then
                if positions and not states.publishDriven and (stream or g.linkSchedule=='strips') then
                    states.fullPose=false
                    if g.linkSchedule then
                        view.fullPose=false
                        view.deferRotation=true
                        -- A free strip publishes every particle at the end
                        -- of its fit, including a collapsed-width swing.
                        if g.linkSchedule=='strips' and not g.dynamic and not g.nested then
                            states.finalOnly,view.finalOnly=true,true
                        end
                    end
                end
                for j=ch.root_swing and 1 or 2,#states do
                    nodes[states[j].node]=states.fullPose and 2 or 1
                    count=count+1
                end
            end
        end
    end
    if count==0 then return end
    -- Unlinked point chains keep a separate CCD history. Read their
    -- predicted particles directly, without a temporary override copy.
    local snapshots={}
    for n,ch in ipairs(p.order) do
        local states=p.chains[n]
        states.directSnapshot=states.stream and not q.chains[n].deferRotation and not states.fullPose
        for j=ch.root_swing and 1 or 2,#states do
            local id=states[j].node
            snapshots[id]=states.directSnapshot and states[j] or sim.overrides[id]
        end
    end
    sim.snapshots=snapshots
    for _,anchor in ipairs(s.anchors) do
        for _,id in ipairs(anchor) do
            if nodes[id]==1 then
                anchor.positions=nodes
                break
            end
        end
    end
    if s.garment then
        p.allStream=not readers and count==#s.def.localBones
        q.allStream=p.allStream
        local complete=true
        for _,b in ipairs(s.def.localBones) do
            if b[7] or not sim.overrides[b[1]] then complete=false;break end
        end
        s.garment.allDriven=complete
        s.garment.bindStreams(nodes,p.allStream)
    end
end

-- Multi-chain contacts need a complete projection on the visible sample.
-- With independent sources the prediction can end at that sample, so a
-- second display solve would repeat both sweeps. Guided chains with live
-- endpoints keep their edge witnesses on this clock. Branches needing an
-- interpolated parent or a recovery pass keep separate display history.
function M.bindLive(obj)
    local p=obj.profiles[1]
    if not p.dynamic or p.def.nested or p.tailRecovery or p.def.shareable then return end
    if obj.garment and not (obj.direct or p.allStream) then return end
    -- Correct containment on one pose, including paired bodies and moving
    -- planes. A segment can retain its own witness on this same clock.
    for _,ch in ipairs(p.order) do
        if ch.attach then return end
    end
    for _,g in ipairs(p.schedules or {}) do
        -- The last fit publishes rotations as well as particle positions.
        g.display,g.live=true,true
    end
    for _,bar in ipairs(p.activeDynamic) do
        bar.relaxBridge=spansChains(bar)
    end
    obj.live,p.live=true,true
    return true
end

local function solveScheduled(p,poses,over,reset,fixed,ordered)
    p.targets=poses
    prepareLinks(p,poses,fixed)
    if not p.schedules then p.schedules=prepareSchedules(p,over) end
    for _,g in ipairs(p.schedules) do
        -- Collider buffers swap on each tick and can be borrowed by the display clock.
        g.cols,g.oldCols,g.fat,g.generation=p.cols,p.oldCols,p.fat,p.generation
        g.frameRounds=p.frameRounds
        if g.borrowed then
            -- The component already has both the current output and history.
        elseif g.linkSchedule=='ordered' then
            ordered(g,poses,over,reset)
        elseif g.linkSchedule=='strips' and not reset then
            local positions=g.stream and not g.display
            solveStrips(g,poses,over,positions)
            if positions then
                for n,ch in ipairs(g.order) do writeOverrides(ch,g.chains[n],poses,over,true) end
            end
        else
            solveIslands(g,poses,over,reset)
            if g.linkSchedule=='strips' then
                for _,states in ipairs(g.chains) do states.dynamicDirty=nil end
            end
        end
        if g.record then saveComponent(g,p.saveTick) end
    end
end

local function solveOrdered(p,poses,over,reset)
    local passes=dynamicPassLimit(p)
    for pass=1,passes do
        local residual=projectGroups(p,poses,over,pass==1 and not reset and sweptImpact)
        if residual<1e-6 then
            if pass>1 and p.deferred then finishOrdered(p,poses,over) end
            break
        end
        for n,ch in ipairs(p.order) do
            local states=p.chains[n]
            if ch.attach then
                local branch=states.garmentFrames or branchPose(ch,states,poses,over)
                local root=branch[ch.j[1][1][1]]
                states[1][1],states[1][2],states[1][3]=root[1],root[2],root[3]
                for i=2,#ch.j do
                    states[i].animation=nil
                    edgeFrame(states[i],ch.j[i],branch[ch.j[i-1][1][1]],branch[ch.j[i][1][1]])
                end
            elseif not ch.root_swing and over[ch.j[1][1][1]] then
                local root=over[ch.j[1][1][1]]
                states[1][1],states[1][2],states[1][3]=root[1],root[2],root[3]
            end
            fitChain(ch,states,2)
            resolveEdges(ch,states,p,reset,true)
            if p.deferred and not states.publishFrames and pass<passes then
                -- Shared roots consume positions even when no rotation is read.
                for i=1,#states do
                    local k=states[i]
                    k.completeX,k.completeY,k.completeZ=k[1],k[2],k[3]
                    if i>1 or ch.root_swing then
                        local out=over[k.node]
                        out[1],out[2],out[3]=k[1],k[2],k[3]
                    end
                end
            else
                writeOverrides(ch,states,poses,over)
            end
        end
        -- Only an intermediate projection needs provisional rotations.
        if pass<passes then stripFrames(p,poses,over) end
    end
    stripFrames(p,poses,over)
    rememberDynamic(p,over)
end
local function fitGroups(p,poses,over,reset,fixed)
    if p.allStream then
        poses=p.streamTargets
    elseif p.garmentOrder then
        -- Links and strip rotations reference the guided rest shape, just as
        -- segment fitting does. Author chain indices remain stable.
        local targets=p.mergedTargets
        if not targets then
            p.mergedMeta={}
            targets=setmetatable({},p.mergedMeta)
            p.mergedTargets=targets
        end
        p.mergedMeta.__index=p.streamTargets or poses
        for _,states in ipairs(p.chains) do
            if not states.stream then
                for node,row in pairs(states.garmentFrames) do targets[node]=row end
            end
        end
        poses=targets
    end
    if p.schedules or p.def.links then return solveScheduled(p,poses,over,reset,fixed,solveOrdered) end
    if p.dynamicOnly then
        p.dynamicCycle=(p.dynamicCycle or 0)+1
        for _,k in ipairs(p.dynamicPoints) do
            k.groupX,k.groupY,k.groupZ=k[1],k[2],k[3]
        end
        local passes=dynamicPassLimit(p)
        for pass=1,passes do
            p.groupPass=pass
            p.terminalProjection=pass==passes
            local residual=projectGroups(p,poses,over,pass==1 and not reset and sweptImpact)
            local changed=false
            for n,ch in ipairs(p.order) do
                local states=p.chains[n]
                if states.dynamicDirty then
                    fitChain(ch,states,max(2,states.dynamicDirty))
                    resolveEdges(ch,states,p,reset,true)
                    states.dynamicDirty=nil
                    for _,k in ipairs(states) do
                        if k.groupX then
                            local x,y,z=k[1],k[2],k[3]
                            if abs(x-k.groupX)+abs(y-k.groupY)+abs(z-k.groupZ)>1e-7 then changed=true end
                            k.groupX,k.groupY,k.groupZ=x,y,z
                        end
                    end
                    if states.groupFrames then
                        states.dynamicVersion=(states.dynamicVersion or 0)+1
                        publishOffsetFrames(ch,states,poses,over,2)
                    end
                    states.dynamicWrite=true
                end
            end
            if residual<1e-6 or not changed then break end
        end
        for n,ch in ipairs(p.order) do
            local states=p.chains[n]
            if states.dynamicWrite then
                -- Offset owner rotations already describe this final group pose.
                local published=p.independentFrames and not reset and states.groupFrames
                writeOverrides(ch,states,poses,over,nil,published)
                states.dynamicWrite=nil
            end
        end
        rememberDynamic(p,over)
        return
    end
    solveOrdered(p,poses,over,reset)
end
local function publishGarment(garment,ch,over)
    for n=ch.root_swing and 1 or 2,#ch.j do
        local node=ch.j[n][1][1]
        garment.publish(node,over[node])
    end
end
function M.prepareSwing(obj,ordinary)
    local p=obj.profiles[1]
    if p.dynamicRotation or p.dynamicOnly then return end
    for _,ch in ipairs(p.order) do
        if (ch.segment_count or 0)>0 then return end
    end
    local fast=ordinary.bindSwingContacts(p,obj.overrides)
    if not fast then return end
    -- The swing predictor reads instantaneous point masks. Only a body
    -- addressed by a swept bar needs a curved sweep and fat bounds here.
    p.swingBodies={}
    for _,bar in ipairs(p.activeDynamic) do
        for _,index in ipairs(bar.bodies) do p.swingBodies[index]=true end
    end
    fast.projectBars=function(pass)
        if pass==1 then
            for _,bar in ipairs(p.activeDynamic) do
                bar.ownerA.length,bar.ownerB.length=bar.ownerA.len,bar.ownerB.len
            end
        end
        return projectDynamic(p,obj.overrides,pass==1 and sweptImpact)
    end
    obj.swing=function(inputs,shared)
        collider_points(p,inputs,nil,nil,shared)
        ordinary.swingStep(fast,inputs,obj.overrides,false)
        rememberDynamic(p,obj.overrides)
        return obj.overrides
    end
end

function M.step(obj,poses,reset,positionsOnly,historyOnly)
    if obj.direct then return directStep(obj,poses,reset,fitGroups) end
    local garment=obj.garment
    if garment and garment.directInputs then
        garment.directInputs(obj.profiles[1],poses)
        garment=nil
    elseif garment then garment.begin(poses) end
    for _,p in ipairs(obj.profiles) do
        collider_points(p,garment and garment.colliderPose and garment.colliderPose(p) or poses)
        if garment and garment.streamInputs then garment.streamInputs(p,poses) end
        if p.bucket or p.borrowable then
            borrowComponents(p,p.streamTargets or poses,obj.overrides,reset)
            if p.whole and p.whole.borrowed then
                p.targets=nil
                return positionsOnly and not reset and obj.snapshots or obj.overrides
            end
        end
        for ordinal=1,#p.order do
            local n=p.garmentOrder and p.garmentOrder[ordinal] or ordinal
            local ch,states=p.order[n],p.chains[n]
            local target,driver=poses,garment
            if not states.borrowed then
                if states.stream then
                    driver=nil
                    if p.streamTargets then
                        target=p.streamTargets
                        states.garmentFrames=target
                    end
                elseif garment then target=garment.chain(states)
                else target=branchPose(ch,states,poses,obj.overrides) end
                integrate(ch,states,target,obj.overrides,reset,driver)
                if states.stream and not p.pointProfile then resolveStripPoints(ch,states,p,reset)
                else resolveEdges(ch,states,p,reset,false,not reset) end
                -- Contact chains compute their orientation from the final displayed
                -- edge. Only their positions are needed in the fixed-step samples.
                if p.independentFrames and not reset then
                    publishOffsetFrames(ch,states,poses,obj.overrides,2)
                    states.dynamicWrite=true
                elseif (reset or not states.finalOnly) and (not historyOnly or states.anchorOutput) then
                    writeOverrides(ch,states,poses,obj.overrides,positionsOnly and not reset and states.contact)
                end
                if garment and (driver or states.publishDriven) then publishGarment(garment,ch,obj.overrides) end
            end
        end
        if p.coupled then fitGroups(p,poses,obj.overrides,reset) end
    end
    return positionsOnly and not reset and obj.snapshots or obj.overrides
end
-- Display interpolation runs on its own clock. Sweep from the actual last
-- displayed pose, including frames without a fixed step, before writing bones.
function M.display(obj,poses,over,reset,sameSample,dt)
    if obj.direct then return directDisplay(obj,poses,over,reset,sameSample,dt) end
    local garment=obj.garment
    if garment and garment.directInputs then
        garment.directInputs(obj.profiles[1],poses,sameSample and sameSample.profiles[1])
        garment=nil
    elseif garment then garment.begin(poses,over) end
    for pi,p in ipairs(obj.profiles) do
        if reset then p.tailClock=nil
        elseif p.tails then p.tailClock=(p.tailClock or 0)+(dt or 1/60) end
        if garment and garment.colliderPose then collider_points(p,garment.colliderPose(p))
        else collider_points(p,poses,sameSample and sameSample.profiles[pi]) end
        local synced=sameSample and sameSample.profiles[pi]
        if garment and garment.streamInputs then garment.streamInputs(p,poses,synced) end
        if p.bucket or p.borrowable then
            borrowComponents(p,p.streamTargets or poses,over,reset)
            if p.whole and p.whole.borrowed then
                p.targets=nil
                return over
            end
        end
        if not reset and p.def.nested then
            -- Keep the attachment used by anchorWorld before older chains
            -- on this display clock adjust it for contact.
            for n,ch in ipairs(p.order) do
                if ch.attach then
                    local src,dst=over[ch.attach],p.chains[n].attachSample
                    for i=1,7 do dst[i]=src[i] end
                end
            end
        end
        for ordinal=1,#p.order do
            local n=p.garmentOrder and p.garmentOrder[ordinal] or ordinal
            local ch,states=p.order[n],p.chains[n]
            if ch.attach and not reset and p.def.nested then
                local src,dst=states.attachSample,over[ch.attach]
                local delta=frameDelta(states.delta,src,dst)
                for i=ch.root_swing and 1 or 2,#ch.j do
                    local shown=over[ch.j[i][1][1]]
                    if shown[4] then reframe(shown,shown,src,dst,delta)
                    else
                        local x,y,z=rotate(delta,shown[1]-src[1],shown[2]-src[2],shown[3]-src[3])
                        shown[1],shown[2],shown[3]=dst[1]+x,dst[2]+y,dst[3]+z
                    end
                end
            end
            if states.contact and not states.borrowed then
                local target
                if p.streamTargets and states.stream then
                    target=p.streamTargets
                    states.garmentFrames=target
                elseif garment then
                    target=garment.chain(states)
                    for _,joint in ipairs(ch.j) do garment.joint(joint[1][1],true) end
                else target=branchPose(ch,states,poses,over) end
                local fixed=(not garment or states.stream) and synced and not synced.chains[n].borrowed and synced.chains[n]
                local tailBias=tailWeight(p,states,ch,target,dt,reset)
                for i,j in ipairs(ch.j) do
                    local k=states[i]
                    remember(k)
                    local node=j[1][1]
                    local shown=over[node] or target[node]
                    local x,y,z=shown[1],shown[2],shown[3]
                    if i>1 and not reset and k.requestX then
                        -- Seed the display projection with part of its last correction.
                        -- Dropping it in one frame makes sliding contacts snap back.
                        k[1]=x+(k[1]-k.requestX)/3
                        k[2]=y+(k[2]-k.requestY)/3
                        k[3]=z+(k[3]-k.requestZ)/3
                    else
                        k[1],k[2],k[3]=x,y,z
                    end
                    if tailBias>0 and i>1 then
                        local goal=target[node]
                        local weight=tailBias*(i-1)
                        -- The final two-link solve also restores the tip.
                        if i==#ch.j then weight=weight*.5 end
                        k[1]=k[1]+(goal[1]-k[1])*weight
                        k[2]=k[2]+(goal[2]-k[2])*weight
                        k[3]=k[3]+(goal[3]-k[3])*weight
                    end
                    k.requestX,k.requestY,k.requestZ=x,y,z
                    if i>1 and not reset then
                        -- Share only read-only animated edge geometry when both
                        -- clocks sampled the exact same pose this update.
                        k.animation=not ch.attach and fixed and fixed[i]
                        if not k.animation then edgeFrame(k,j,target[ch.j[i-1][1][1]],target[node]) end
                    end
                end
                -- The reset sample is the simulation's just-solved world pose.
                -- It seeds the next sweep directly, including joint rotations.
                if not reset then
                    fitChain(ch,states,2)
                    if states.stream and not p.pointProfile then resolveStripPoints(ch,states,p,false)
                    else resolveEdges(ch,states,p,false) end
                    if p.independentFrames then
                        publishOffsetFrames(ch,states,poses,over,2)
                        states.dynamicWrite=true
                    elseif not states.finalOnly then writeOverrides(ch,states,poses,over,states.deferRotation) end
                end
            end
            if garment and (not states.stream or states.publishDriven) then publishGarment(garment,ch,over) end
        end
        if p.coupled and not reset then
            fitGroups(p,poses,over,false,synced)
            if p.tails then recoverTails(p,poses,over,dt or 1/60) end
        elseif reset and p.borrowable then
            -- Reset seeds the display history directly from the fixed pose.
            -- There is no display projection to publish that first sample.
            for _,group in ipairs(p.borrowable) do saveComponent(group) end
        end
        if p.dynamic and reset then rememberDynamic(p,over) end
    end
    return over
end
return M

end)()
local function qmul(a,b,out)
    local x,y,z,w=a[1],a[2],a[3],a[4]
    local i,j,k,s=b[1],b[2],b[3],b[4]
    out=out or {}
    out[1],out[2],out[3],out[4]=w*i+x*s+y*k-z*j,w*j-x*k+y*s+z*i,w*k+x*j-y*i+z*s,w*s-x*i-y*j-z*k
    return out
end
local function inv(q) return {-q[1],-q[2],-q[3],q[4]} end
local function transform(out,px,py,pz,i,j,k,w,x,y,z,qx,qy,qz,qw)
    local a,b,c=2*(j*z-k*y),2*(k*x-i*z),2*(i*y-j*x)
    out[1],out[2],out[3]=px+x+w*a+j*c-k*b,py+y+w*b+k*a-i*c,pz+z+w*c+i*b-j*a
    if not qx then out[4]=nil;return out end
    out[4],out[5],out[6],out[7]=w*qx+i*qw+j*qz-k*qy,w*qy-i*qz+j*qw+k*qx,
        w*qz+i*qy-j*qx+k*qw,w*qw-i*qx-j*qy-k*qz
    return out
end
local function localPose(out,parent,world)
    return transform(out,0,0,0,-parent[4],-parent[5],-parent[6],parent[7],
        world[1]-parent[1],world[2]-parent[2],world[3]-parent[3],world[4],world[5],world[6],world[7])
end
local function qengine(x,y,z,w)
    local n=math.sqrt(x*x+y*y+z*z)
    if n<1e-8 then return E.Quaternion.axis_angle(E.Vector3(1,0,0),0) end
    return E.Quaternion.axis_angle(E.Vector3(x/n,y/n,z/n),2*math.atan2(n,w))
end
local function angles(q,out)
    local x,y,z,w=unpack(q)
    local r11=1-2*(y*y+z*z);local r21=2*(x*y+w*z);local r31=2*(x*z-w*y)
    local cy=math.sqrt(r11*r11+r21*r21)
    local a,b,c=math.atan2(2*(y*z+w*x),1-2*(x*x+y*y)),math.atan2(-r31,cy),math.atan2(r21,r11)
    if cy<.000002 then a,c=math.atan2(-2*(y*z-w*x),1-2*(x*x+z*z)),0
    else
        local pi=math.pi
        local aa,bb,cc=a+(a>0 and -pi or pi),(b>=0 and pi or -pi)-b,c+(c>0 and -pi or pi)
        if math.abs(aa)+math.abs(bb)+math.abs(cc)<math.abs(a)+math.abs(b)+math.abs(c) then a,b,c=aa,bb,cc end
    end
    out=out or {}
    out[1],out[2],out[3]=math.deg(a),math.deg(b),math.deg(c)
    return out
end
local function curve(points,x)
    local previous=points[1]
    for _,p in ipairs(points) do
        if x<=p[1] then
            if p==previous then return p[2],p[3],p[4] end
            local t=(x-previous[1])/(p[1]-previous[1])
            return previous[2]+t*(p[2]-previous[2]),previous[3]+t*(p[3]-previous[3]),previous[4]+t*(p[4]-previous[4])
        end
        previous=p
    end
    return previous[2],previous[3],previous[4]
end
-- Shared by independent V2 sampling and the same-tick garment solver.
local function garmentCurve(points,x,kind,tangents)
    if not kind or kind==0 then return curve(points,x) end
    local lo,hi=1,#points
    if x<=points[lo][1] then return unpack(points[lo],2,4) end
    if x>=points[hi][1] then return unpack(points[hi],2,4) end
    while hi-lo>1 do
        local mid=math.floor((hi+lo)/2)
        if x<points[mid][1] then hi=mid else lo=mid end
    end
    local a,b=points[lo],points[hi]
    local h=b[1]-a[1]
    local t=(x-a[1])/h
    local eased
    if kind==4 then
        eased=t*t*t*(10+t*(6*t-15))
    else
        eased=t*t*(3-2*t)
    end
    if kind==1 or kind==4 then
        return a[2]+eased*(b[2]-a[2]),a[3]+eased*(b[3]-a[3]),a[4]+eased*(b[4]-a[4])
    end
    -- PCHIP and editable Hermite both store derivatives per degree of input.
    local m,n=tangents[lo],tangents[hi]
    local left,right=h*t*(1-t)^2,h*t*t*(t-1)
    return a[2]+eased*(b[2]-a[2])+left*m[1]+right*n[1],
        a[3]+eased*(b[3]-a[3])+left*m[2]+right*n[2],
        a[4]+eased*(b[4]-a[4])+left*m[3]+right*n[3]
end
local function driverAngles(s,input)
    local driver=s.drivers[input]
    if driver.frame~=s.frame then
        local q=s.rotations
        local relative=driver.relative or {}
        driver.relative=relative
        local parent=q[input[2]]
        local invParent=driver.invParent or {}
        driver.invParent=invParent
        invParent[1],invParent[2],invParent[3],invParent[4]=-parent[1],-parent[2],-parent[3],parent[4]
        qmul(invParent,q[input[1]],relative)
        driver.neutral=driver.neutral or inv(input[3])
        driver.angles=angles(qmul(driver.neutral,relative,relative),driver.angles)
        driver.frame=s.frame
    end
    return driver.angles
end
local function mappedRotation(r,first,second,interpolate,firstAxis,out)
    local ax,ay,az=0,0,0
    for i=firstAxis or 1,#r.axes do
        local axis=r.axes[i]
        local x,y,z=interpolate(axis[4],first[i]*axis[1],axis[5],axis[6])
        if second then
            local u,v,w=interpolate(axis[4],second[axis[3]]*axis[2],axis[5],axis[6])
            if r.mode==1 then
                x,y,z=math.max(x,u),math.max(y,v),math.max(z,w)
            elseif r.mode==3 then
                x=math.max(-180,math.min(180,x+u))
                y=math.max(-180,math.min(180,y+v))
                z=math.max(-180,math.min(180,z+w))
            else
                x,y,z=math.min(x,u),math.min(y,v),math.min(z,w)
            end
        end
        ax,ay,az=ax+x,ay+y,az+z
    end
    ax,ay,az=math.rad(ax)*.5,math.rad(ay)*.5,math.rad(az)*.5
    local sx,cx=math.sin(ax),math.cos(ax)
    local sy,cy=math.sin(ay),math.cos(ay)
    local sz,cz=math.sin(az),math.cos(az)
    -- Compose Z * Y * X in the same multiplication order as qmul.
    local i,j,k,s=-sz*sy,cz*sy,sz*cy,cz*cy
    local x,y,z,w=s*sx+i*cx,j*cx+k*sx,-j*sx+k*cx,s*cx-i*sx
    local t=r.influence or 1
    if t<1 then
        local sign=w<0 and -1 or 1
        local a=math.acos(math.min(1,math.abs(w)))
        if a<1e-8 then x,y,z,w=0,0,0,1
        else
            local scale=sign*math.sin(t*a)/math.sin(a)
            x,y,z,w=scale*x,scale*y,scale*z,math.cos(t*a)
        end
    end
    out=out or {}
    out[1],out[2],out[3],out[4]=x,y,z,w
    return out
end

local function ruleRotation(s,r)
    return mappedRotation(r,driverAngles(s,r.inputs[1]),r.inputs[2] and driverAngles(s,r.inputs[2]),s.interpolate,nil,s.ruleScratch)
end
local function compose(out,parent,p,q)
    return transform(out,parent[1],parent[2],parent[3],parent[4],parent[5],parent[6],parent[7],
        p[1],p[2],p[3],q[1],q[2],q[3],q[4])
end
-- A rigid descendant inherits the input revision of its animation source.
-- Live helpers and driven bones start their own group in hierarchy order.
local function poseGroups(def)
    local groups,owners={},{}
    for _,node in ipairs(def.sources) do
        if not owners[node] then
            local group={node,bones={}}
            groups[#groups+1]=group
            owners[node]=group
        end
    end
    for _,bone in ipairs(def.localBones) do
        local node=bone[1]
        local group=owners[bone[2]]
        if bone[5] or bone[7] then
            group={bones={},driven=true}
            groups[#groups+1]=group
        end
        owners[node]=group
        group[#group+1]=node
        group.bones[#group.bones+1]=bone
    end
    return groups
end
-- Filter the hierarchy and interpolation rows together. A driven group
-- starts with a bone, whereas an ordinary group starts with its live source.
local function selectPoseGroups(groups,omit)
    local selected={}
    for _,group in ipairs(groups) do
        local keep={bones={},driven=group.driven}
        if not group.driven then keep[1]=group[1] end
        for _,b in ipairs(group.bones) do
            if not omit[b[1]] then
                keep[#keep+1]=b[1]
                keep.bones[#keep.bones+1]=b
            end
        end
        if #keep>0 then selected[#selected+1]=keep end
    end
    return selected
end
-- Raw and normalized samples use positive and negative revisions. Until a
-- fractional tick needs its own buffers, cycle the rig's ordinary animation
-- samples through them. Reserve two idle buffers permanently on first use.
local function reserveSubsteps(s,live)
    local raw={}
    for _,sample in ipairs(s.samples) do
        if sample==s.previous or sample==s.lastFixed or sample==live or s.subB then
            raw[#raw+1]=sample
        elseif not s.subA then s.subA=sample
        else s.subB=sample end
    end
    s.samples,s.warmSlot=raw,nil
end

-- Independent parts of the same actor sample their common animation through
-- separate float matrices. Reconcile only roundoff in matching source samples
-- before deriving targets. Never round a simulated particle or its history.
local function sharedSources(s,scope)
    local sources=s.sourceNames
    if not sources then
        sources={}
        local names={}
        for _,bone in ipairs(s.def.localBones) do names[bone[1]]=bone[6] end
        -- Match the first authored pair by name, never by a part-local index.
        -- Unrelated groups can have the same external source names.
        local link=s.def.links[1]
        local left=names[s.def.chains[link[1]].j[2][1][1]]
        local right=names[s.def.chains[link[2]].j[2][1][1]]
        if not left or not right then
            s.sourceNames=sources
            return
        end
        local prefix=#left.."/"..left..#right.."/"..right.."/"
        for _,entry in ipairs(s.def.guards) do
            if not names[entry[1]] then sources[entry[1]]=prefix..entry[2] end
        end
        s.sourceNames,s.rawSources=sources,{}
    end
    scope.animation=scope.animation or {}
    return sources,scope.animation
end
-- At large world coordinates two single-precision transforms can differ
-- by several micrometres. Bound the relative tolerance to 0.1 mm even
-- near the map boundary. Quaternion components have a fixed unit scale.
local function samePosition(a,b)
    local delta=math.abs(a-b)
    return delta<=1e-6 or (delta<=1e-4 and delta<=math.abs(a)*2^-22)
end
local function sample(s,scope)
    local poses
    local warm=s.warmSlot
    if warm then
        poses=s.samples[warm]
    end
    if not poses or poses==s.previous or poses==s.lastFixed then
        for i=1,#s.samples do
            local buffer=s.samples[i]
            if buffer~=s.previous and buffer~=s.lastFixed then poses=buffer;break end
        end
    end
    s.frame=s.frame+1
    local previous=s.previous
    local stationary=previous~=nil and not s.passive
    local inputs=s.sampledInputs
    local capture=inputs and inputs.capture
    local names,animation
    if scope and scope.components and s.def.links and s.def.links[1] and not s.def.dynamic then
        names,animation=sharedSources(s,scope)
    end
    for _,n in ipairs(s.sampleSources or s.def.sources) do
        local v=poses[n] or {}
        local input=inputs and inputs[n]
        if input then
            -- The first subprofile sampled the same external bone this
            -- update. Keep private revisions and sweep history in each.
            v[1],v[2],v[3]=input[1],input[2],input[3]
            v[4],v[5],v[6],v[7]=input[4],input[5],input[6],input[7]
        else
            v[1],v[2],v[3]=E.Vector3.to_elements(U.world_position(s.u,n))
            v[4],v[5],v[6],v[7]=E.Quaternion.to_elements(U.world_rotation(s.u,n))
        end
        local name=names and names[n]
        if name then
            -- Keep a separate raw sample for sibling views and the frame
            -- donor. An idle pose buffer can be recycled by a fractional tick.
            local raw=input
            if not raw then
                raw=s.rawSources[n] or {}
                s.rawSources[n]=raw
                raw[1],raw[2],raw[3]=v[1],v[2],v[3]
                raw[4],raw[5],raw[6],raw[7]=v[4],v[5],v[6],v[7]
                if capture then inputs[n]=raw end
            end
            local a=animation[name]
            if not a then
                animation[name]=raw
            elseif samePosition(a[1],v[1]) and samePosition(a[2],v[2]) and samePosition(a[3],v[3])
                and math.abs(a[4]-v[4])<=1e-6 and math.abs(a[5]-v[5])<=1e-6
                and math.abs(a[6]-v[6])<=1e-6 and math.abs(a[7]-v[7])<=1e-6 then
                v[1],v[2],v[3]=a[1],a[2],a[3]
                v[4],v[5],v[6],v[7]=a[4],a[5],a[6],a[7]
            end
        end
        local old=previous and previous[n]
        if old and v[1]==old[1] and v[2]==old[2] and v[3]==old[3] and
            v[4]==old[4] and v[5]==old[5] and v[6]==old[6] and v[7]==old[7] then
            v.version=old.version
        else
            v.version=s.frame
            stationary=false
        end
        -- On a stationary frame the scratch sample can be recycled by
        -- substeps immediately. The previous raw sample stays pinned.
        if capture and not input and not name then inputs[n]=stationary and old or v end
        if s.driverNodes[n] then
            local q=s.rotations[n] or {}
            q[1],q[2],q[3],q[4]=v[4],v[5],v[6],v[7]
            s.rotations[n]=q
        end
        poses[n]=v
    end
    for _,node in ipairs(s.externalDrivers) do
        local x,y,z,w=E.Quaternion.to_elements(U.world_rotation(s.u,node))
        local q=s.rotations[node] or {}
        if x~=q[1] or y~=q[2] or z~=q[3] or w~=q[4] then stationary=false end
        q[1],q[2],q[3],q[4]=x,y,z,w
        s.rotations[node]=q
    end
    if stationary then return previous end
    for _,group in ipairs(s.poseGroups) do
        local bones=group.bones
        if #bones>0 then
            local first=poses[bones[1][1]]
            local version=group.driven and s.frame or poses[group[1]].version
            if not first or first.version~=version then
                for _,b in ipairs(bones) do
                    local p,q=b[3],b[4]
                    if b[7] then
                        local live=s.passive[b[1]]
                        p,q=live[1],live[2]
                        p[1],p[2],p[3]=E.Vector3.to_elements(U.local_position(s.u,b[1]))
                        q[1],q[2],q[3],q[4]=E.Quaternion.to_elements(U.local_rotation(s.u,b[1]))
                    end
                    if b[5] and not s.garment then
                        q=qmul(q,ruleRotation(s,s.def.rules[b[5]]),s.localRot[b[1]])
                        s.localRot[b[1]]=q
                    end
                    local row=compose(poses[b[1]] or {},poses[b[2]],p,q)
                    row.version=version
                    poses[b[1]]=row
                end
            end
        end
    end
    if warm then s.warmSlot=warm<5 and warm+1 or nil end
    return poses
end
local function blendPose(out,a,b,t)
    out[1],out[2],out[3]=a[1]+t*(b[1]-a[1]),a[2]+t*(b[2]-a[2]),a[3]+t*(b[3]-a[3])
    if not b[4] then out[4]=nil;return out end
    local x,y,z,w=a[4],a[5],a[6],a[7]
    local i,j,k,s=b[4],b[5],b[6],b[7]
    if x*i+y*j+z*k+w*s<0 then i,j,k,s=-i,-j,-k,-s end
    x,y,z,w=x+t*(i-x),y+t*(j-y),z+t*(k-z),w+t*(s-w)
    local inv=1/math.sqrt(x*x+y*y+z*z+w*w)
    out[4],out[5],out[6],out[7]=x*inv,y*inv,z*inv,w*inv
    return out
end

local function interpolateInput(groups,a,b,t,out)
    for _,group in ipairs(groups) do
        local id=group[1]
        local old,row,dst=a[id],b[id],out[id]
        local version=old.version==row.version and -row.version
        if not version or not dst or dst.version~=version then
            for i=1,#group do
                id=group[i]
                dst=blendPose(out[id] or {},a[id],b[id],t)
                dst.version=version
                out[id]=dst
            end
        end
    end
    return out
end
local function writePose(s,poses,over,anchorParents,group)
    local resolved=s.written
    local bones,unit=s.def.localBones,s.u
    local setPosition,setRotation,vector=U.set_local_position,U.set_local_rotation,E.Vector3
    local indices=group and group.outputMap
    local writes
    if indices then
        -- Only consume engine temporaries from a completed peer on this
        -- display tick. Each part still receives its own full bone palette.
        local replay=group.replay
        if replay then
            group.replay=nil
            for index=1,#bones do
                local id=bones[index][1]
                local slot=indices[id]
                setPosition(unit,id,replay[slot])
                setRotation(unit,id,replay[-slot])
            end
            if not s.deferUpdate then W.update_unit(s.w,s.u) end
            return
        end
        writes=group.writes or {}
        group.writes=writes
    end
    for index=1,#bones do
        local b=bones[index]
        local node,parent=b[1],b[2]
        local driven=over[node]
        if b[7] then
            local world=resolved[parent] and (s.inherited[node] or {})
            if world then
                local live=s.passive[node]
                s.inherited[node]=world
                compose(world,resolved[parent],live[1],s.localRot[node] or live[2])
            end
            resolved[node]=world
        elseif driven then
            local frame=resolved[parent] or (anchorParents and anchorParents[node]) or poses[parent]
            local x,y,z=driven[1]-frame[1],driven[2]-frame[2],driven[3]-frame[3]
            local i,j,k,w=-frame[4],-frame[5],-frame[6],frame[7]
            local ax,ay,az=2*(j*z-k*y),2*(k*x-i*z),2*(i*y-j*x)
            local position=vector(x+w*ax+j*az-k*ay,y+w*ay+k*ax-i*az,z+w*az+i*ay-j*ax)
            setPosition(unit,node,position)
            local qx,qy,qz,qw=driven[4],driven[5],driven[6],driven[7]
            local rotation=qengine(w*qx+i*qw+j*qz-k*qy,w*qy-i*qz+j*qw+k*qx,
                w*qz+i*qy-j*qx+k*qw,w*qw-i*qx-j*qy-k*qz)
            setRotation(unit,node,rotation)
            if writes then
                local slot=indices[node]
                writes[slot],writes[-slot]=position,rotation
            end
            resolved[node]=driven
        else
            -- Animation-only descendants inherit their simulated parent's
            -- final transform, including helpers between two simulated bones.
            local pos,q=b[3],s.localRot[node] or b[4]
            setPosition(unit,node,vector(pos[1],pos[2],pos[3]))
            setRotation(unit,node,qengine(q[1],q[2],q[3],q[4]))
            if resolved[parent] then
                local world=s.inherited[node] or {}
                s.inherited[node]=world
                resolved[node]=compose(world,resolved[parent],pos,q)
            else resolved[node]=nil end
        end
    end
    if not s.deferUpdate then W.update_unit(s.w,s.u) end
    if writes then group.published=group.history end
end
-- Hold display samples in the chain root frame. The character can translate
-- or turn between solver ticks while the two shape samples stay comparable.
local function anchorGroups(chains)
    local rows,roots={},{}
    for _,chain in ipairs(chains) do
        local root=chain.j[1][1][1]
        local nodes=not chain.attach and roots[root]
        if not nodes then
            nodes={root=root,attach=chain.attach}
            rows[#rows+1]=nodes
            if chain.attach then nodes.frame,nodes.delta={},{} else roots[root]=nodes end
        end
        for n=chain.root_swing and 1 or 2,#chain.j do nodes[#nodes+1]=chain.j[n][1][1] end
    end
    return rows
end
local function anchorMatrix(a)
    local x,y,z,w=a[4],a[5],a[6],a[7]
    local xx,yy,zz=2*x*x,2*y*y,2*z*z
    local xy,xz,yz=2*x*y,2*x*z,2*y*z
    local wx,wy,wz=2*w*x,2*w*y,2*w*z
    return 1-yy-zz,xy-wz,xz+wy,xy+wz,1-xx-zz,yz-wx,xz-wy,yz+wx,1-xx-yy
end
local function displayAnchor(nodes,pose,over)
    local anchor=pose[nodes.root]
    if nodes.attach then
        return Solver.attachedPose(nodes.frame,anchor,pose[nodes.attach],over[nodes.attach],nodes.delta)
    end
    return anchor
end
local function anchorLocal(s,pose,over,out,anchors)
    out=out or {}
    local exact=s.positionSamples and not s.sampleSources
    for _,nodes in ipairs(anchors or (out==over and s.reverseAnchors) or s.anchors) do
        local a=displayAnchor(nodes,pose,over)
        local px,py,pz=a[1],a[2],a[3]
        local xx,xy,xz,yx,yy,yz,zx,zy,zz=anchorMatrix(a)
        for i=1,#nodes do
            local id=nodes[i]
            local v=over[id]
            local row=out[id]
            if not row then row={};out[id]=row end
            if s.localNodes and s.localNodes[id] then
                if row~=v then for j=1,7 do row[j]=v[j] end end
            elseif exact or (nodes.positions and nodes.positions[id]==1) then
                transform(row,0,0,0,-a[4],-a[5],-a[6],a[7],v[1]-px,v[2]-py,v[3]-pz)
            elseif v[4] and not s.positionSamples then localPose(row,a,v)
            else
                local x,y,z=v[1]-px,v[2]-py,v[3]-pz
                row[1],row[2],row[3],row[4]=xx*x+yx*y+zx*z,xy*x+yy*y+zy*z,xz*x+yz*y+zz*z,nil
            end
        end
    end
    return out
end
local function anchorWorld(s,pose,prior,current,phase)
    local out=s.shown
    local lead=phase+1/3
    local exact=s.positionSamples and not s.sampleSources
    for _,nodes in ipairs(s.anchors) do
        if nodes.relative then
            -- No descendant outside this branch observes world space.
            for i=1,#nodes do
                local id=nodes[i]
                if prior and phase~=0 then
                    out[id]=blendPose(nodes.relative[i],prior[id],current[id],phase)
                else
                    out[id]=prior and prior[id] or current[id]
                end
            end
        else
            local a=displayAnchor(nodes,pose,out)
            local px,py,pz=a[1],a[2],a[3]
            local xx,xy,xz,yx,yy,yz,zx,zy,zz=anchorMatrix(a)
            for i=1,#nodes do
                local id=nodes[i]
                local v=current[id]
                local row=out[id]
                if not row then row={};out[id]=row end
                if exact or (nodes.positions and nodes.positions[id]==1) then
                    local x,y,z=v[1],v[2],v[3]
                    if prior then
                        local old=prior[id]
                        x,y,z=old[1]+lead*(x-old[1]),old[2]+lead*(y-old[2]),old[3]+lead*(z-old[3])
                    end
                    transform(row,px,py,pz,a[4],a[5],a[6],a[7],x,y,z)
                elseif v[4] and not s.positionSamples then
                    if prior then v=blendPose(s.blendScratch,prior[id],v,s.display and s.display.collisionNodes[id] and lead or phase) end
                    transform(row,px,py,pz,a[4],a[5],a[6],a[7],v[1],v[2],v[3],v[4],v[5],v[6],v[7])
                else
                    local x,y,z=v[1],v[2],v[3]
                    if prior then
                        local old=prior[id]
                        x,y,z=old[1]+lead*(x-old[1]),old[2]+lead*(y-old[2]),old[3]+lead*(z-old[3])
                    end
                    row[1],row[2],row[3],row[4]=px+xx*x+xy*y+xz*z,py+yx*x+yy*y+yz*z,pz+zx*x+zy*y+zz*z,nil
                end
            end
        end
    end
    return out
end
local function newPoseState(w,u,id,def,step,route)
    -- An attachment may require a separate interpolation frame but its
    -- animated root need only be checked once for a teleport.
    local roots,seen={},{}
    for _,chain in ipairs(def.chains) do
        local id=chain.j[1][1][1]
        if not seen[id] then roots[#roots+1]=id;seen[id]=true end
    end
    -- Multiple pose rules can read the same joint pair and neutral rotation.
    -- Share only exactly equal drivers within this unit. Guided garments use
    -- their own fixed-step inputs; all independent rules use ordinary sampling.
    local drivers,driverNodes,unique={},{},{}
    for _,rule in ipairs(route~="garment" and def.rules or {}) do
        for _,input in ipairs(rule.inputs) do
            local key=string.format("%d/%d/%.17g/%.17g/%.17g/%.17g",input[1],input[2],unpack(input[3]))
            unique[key]=unique[key] or {}
            drivers[input]=unique[key]
            driverNodes[input[1]],driverNodes[input[2]]=true,true
        end
    end
    local passive
    for _,b in ipairs(def.localBones) do
        if b[7] then
            passive=passive or {}
            passive[b[1]]={{},{}}
        end
    end
    -- Some pose rules read engine rotations outside the sampled hierarchy.
    -- These can move even while every sampled physics root is stationary.
    local outside={}
    for node in pairs(driverNodes) do outside[node]=true end
    for _,node in ipairs(def.sources) do outside[node]=nil end
    local externalDrivers={}
    for node in pairs(outside) do externalDrivers[#externalDrivers+1]=node end
    return {u=u,w=w,id=id,def=def,step=step,interpolate=route=="curve" and garmentCurve or curve,
        passive=passive,poseGroups=poseGroups(def),
        anchors=anchorGroups(def.chains),roots=roots,localRot={},written={},inherited={},shown={},blendScratch={},
        samples={{},{},{},{},{}},warmSlot=#def.chains>0 and 1 or nil,
        ruleScratch={},drivers=drivers,driverNodes=driverNodes,externalDrivers=externalDrivers,rotations={},frame=0}
end

local function stepViews(s,dt,scope)
    -- A reader can be separated from another reader by any number of
    -- views. Seed only this frame's external inputs, never a previous
    -- view's entire pose (its stream may have stopped sampling a node).
    local inputs=s.viewInputs
    inputs.capture=true
    local supplied=s.sampledInputs
    for _,id in ipairs(s.def.sources) do inputs[id]=supplied and supplied[id] end
    if s.frameBodies then
        for i=1,#s.def.cols do s.frameBodies[i]=nil end
    end
    for _,child in ipairs(s.views) do
        child.sampledInputs,child.sampledCols=inputs,s.sampledCols
        child.step(child,dt,scope)
    end
    -- A subsequent contact clock may also read this table. It must
    -- never append sources outside this batch's invalidation list.
    inputs.capture=nil
end

-- V2 only. Rules read world rotations from this solver tick. Physical targets
-- change the animated spring reference before length, angle and contact projection.
local function garmentProgram(s)
    local bones,rules={},{}
    for _,bone in ipairs(s.def.localBones) do bones[bone[1]]=bone end
    local solved,output,visiting={},{},{}
    local pairsByKey={}
    for _,r in ipairs(s.def.rules) do
        local cache={rule=r,localRotation={}}
        rules[r.target]=cache
        for i,input in ipairs(r.inputs) do
            local key=string.format("%d/%d/%.17g/%.17g/%.17g/%.17g",input[1],input[2],unpack(input[3]))
            local pair=pairsByKey[key]
            if not pair then
                pair={src=input[1],ref=input[2],neutralInv=inv(input[3]),a={},b={},rotation={},revision=0}
                pairsByKey[key]=pair
            end
            cache[i]=pair
        end
    end
    local raw,frames,stage,pending
    local observed
    local function sameRotation(saved,row)
        local x,y,z,w=row[4],row[5],row[6],row[7]
        return x==saved[1] and y==saved[2] and z==saved[3] and w==saved[4] and
            -- atan2 distinguishes signed zeros at the Euler branch cut.
            (x~=0 or 1/x==1/saved[1]) and (y~=0 or 1/y==1/saved[2]) and
            (z~=0 or 1/z==1/saved[3]) and (w~=0 or 1/w==1/saved[4])
    end
    local function relative(pair)
        -- The fixed and display solvers publish and mutate rows in place, even
        -- between reads in one chain. Snapshot only the resolved rotation.
        local src,ref=observed(pair.src),observed(pair.ref)
        local a,b=pair.a,pair.b
        if not sameRotation(a,src) or not sameRotation(b,ref) then
            a[1],a[2],a[3],a[4]=src[4],src[5],src[6],src[7]
            b[1],b[2],b[3],b[4]=ref[4],ref[5],ref[6],ref[7]
            -- A pair owns one angle buffer. Consumers track its revision,
            -- since several rules can read it between two input changes.
            local q=pair.rotation
            q[1],q[2],q[3],q[4]=-b[1],-b[2],-b[3],b[4]
            qmul(q,a,q)
            pair.value=angles(qmul(pair.neutralInv,q,q),pair.value)
            pair.revision=pair.revision+1
        end
        return pair.value
    end
    local function posed(node,parent,apply,out)
        local bone=bones[node]
        local p,q=bone[3],bone[4]
        if bone[7] then
            local live=localPose({},raw[bone[2]],raw[node])
            p,q=live,{live[4],live[5],live[6],live[7]}
        end
        local cache=apply and rules[node]
        if cache then
            assert(not visiting[node],"cyclic garment driver")
            visiting[node]=true
            local first,second=relative(cache[1]),cache[2] and relative(cache[2])
            local a,b=cache[1].revision,cache[2] and cache[2].revision
            if a~=cache.first or b~=cache.second then
                cache.rotation=mappedRotation(cache.rule,first,second,garmentCurve,cache.firstAxis,cache.rotation)
                cache.first,cache.second=a,b
                if not bone[7] then qmul(q,cache.rotation,cache.localRotation) end
            end
            -- An inherited live bone can change even with the same driver.
            q=bone[7] and qmul(q,cache.rotation) or cache.localRotation
            visiting[node]=nil
        end
        return compose(out or {},parent,p,q),q
    end
    function observed(node)
        local hit=solved[node]
        if hit then return hit end
        local b=bones[node]
        if not b then return assert(raw[node],"missing garment input") end
        return posed(node,observed(b[2]),true)
    end
    local function parentFrame(node)
        local hit=frames[node]
        if hit and hit.stage==stage then return hit end
        if solved[node] or not bones[node] then return observed(node) end
        return posed(node,parentFrame(bones[node][2]),true)
    end
    local function joint(node,apply)
        local reuse=pending
        pending=nil
        if apply and reuse==node then return frames[node] end
        local b=bones[node]
        if not b then
            frames[node]=raw[node]
            return raw[node]
        end
        local parent=parentFrame(b[2])
        local row=posed(node,parent,apply,frames[node])
        row.stage=stage
        frames[node]=row
        -- Only the very next joint(true) may reuse a rule-free rest transform.
        -- publish changes solved, but parentFrame prefers this staged parent,
        -- which only another joint call could have overwritten.
        if not apply and not rules[node] and not b[7] and parent==frames[b[2]] and parent.stage==stage then pending=node end
        return row
    end
    local api={}
    if s.def.links or s.def.dynamic then
        local function zeroAxis(axis)
            for _,key in ipairs(axis[4]) do
                if key[2]~=0 or key[3]~=0 or key[4]~=0 then return false end
            end
            for _,slope in ipairs(axis[6] or {}) do
                if slope[1]~=0 or slope[2]~=0 or slope[3]~=0 then return false end
            end
            return true
        end
        for _,cache in pairs(rules) do
            local axes=cache.rule.axes
            local first=1
            while first<=#axes and zeroAxis(axes[first]) do first=first+1 end
            cache.firstAxis=first
        end
    end
    -- Independent animated targets are read-only, even when the chains that
    -- consume them have different constraints or histories. Compare rest and
    -- driver data once per pairing, then only the actual inputs of this tick.
    local function equalProgramData(a,b)
        if a==b then return a~=0 or 1/a==1/b end
        if type(a)~="table" or type(b)~="table" then return false end
        for k,v in pairs(a) do
            if not equalProgramData(v,b[k]) then return false end
        end
        for k in pairs(b) do if a[k]==nil then return false end end
        return true
    end
    local function targetBranches(order)
        local list,owner,slot={},{},{}
        for _,bone in ipairs(order) do
            local id,parent=bone[1],bone[2]
            local branch=owner[parent]
            if not branch then
                -- Component keys begin with a numeric length. Use a separate
                -- prefix for guide rows on the same actor and sample clock.
                branch={key="guide/"..bone[6],sources={parent},program={},rows={}}
                list[#list+1]=branch
            end
            owner[id]=branch
            branch[#branch+1]=bone
            slot[id]=#branch
            local op={bone[3],bone[4],parent=slot[parent]}
            local cache=rules[id]
            if cache then
                local rule=cache.rule
                op.axes,op.mode,op.influence=rule.axes,rule.mode,rule.influence
                for _,input in ipairs(rule.inputs) do
                    op[#op+1]=input[3]
                    local sources=branch.sources
                    sources[#sources+1]=input[1]
                    sources[#sources+1]=input[2]
                end
            end
            branch.program[#branch]=op
        end
        return list
    end
    local function matches(branch,peer,inputs,other)
        if branch.peer~=peer.program then
            branch.peer=peer.program
            branch.equivalent=equalProgramData(branch.program,peer.program)
        end
        if not branch.equivalent then return false end
        for i=1,#branch.sources do
            local a,b=inputs[branch.sources[i]],other[peer.sources[i]]
            if a[1]~=b[1] or a[2]~=b[2] or a[3]~=b[3] or a[4]~=b[4] or
               a[5]~=b[5] or a[6]~=b[6] or a[7]~=b[7] then return false end
            -- atan2 can distinguish equal rotations with opposite signed zeros.
            for j=1,7 do
                if a[j]==0 and 1/a[j]~=1/b[j] then return false end
            end
        end
        return true
    end
    -- A complete independent copy can check its source rows directly.
    -- Only skip expansion if every named output follows the same program.
    function api.sameTargets(p,inputs,base,other)
        local list,peers=p.targetBranches,base.targetBranches
        if not list or not peers or #list~=#peers then return false end
        for i=1,#list do
            local branch,peer=list[i],peers[i]
            if branch.namedPeer~=peer.program then
                if #branch~=#peer then return false end
                for j=1,#branch do
                    if branch[j][6]~=peer[j][6] then return false end
                end
                branch.namedPeer=peer.program
            end
            if not matches(branch,peer,inputs,other) then return false end
        end
        return true
    end
    local function guide(p,inputs,order,targets)
        raw=inputs
        -- Intermediate catch-up samples are overwritten before the next
        -- part starts. Only offer the final sample on each actor clock.
        local bucket=not p.saveTick and p.bucket
        local branches=p.targetBranches
        if not bucket and not branches then
            for i=1,#order do
                local b=order[i]
                targets[b[1]]=posed(b[1],targets[b[2]],true,targets[b[1]])
            end
            return
        end
        if not branches then
            branches=targetBranches(order)
            p.targetBranches=branches
        end
        for i=1,#branches do
            local branch=branches[i]
            local peer=bucket and bucket[branch.key]
            if peer and matches(branch,peer,inputs,peer.inputs) then
                for j=1,#branch do targets[branch[j][1]]=peer.rows[j] end
            else
                -- Borrowed rows are read-only. Always compose fresh samples
                -- into the current branch's private buffers.
                local rows=branch.rows
                for j=1,#branch do
                    local b=branch[j]
                    local id=b[1]
                    local row=rows[j] or {}
                    if rules[id] then
                        posed(id,targets[b[2]],true,row)
                    else
                        compose(row,targets[b[2]],b[3],b[4])
                    end
                    rows[j],targets[id]=row,row
                end
                if bucket and not peer then
                    branch.inputs=inputs
                    bucket[branch.key]=branch
                end
            end
        end
    end
    -- This branch fuses target construction and strip relaxation. The
    -- independent sampler below also covers authored gains and mixed links.
    local direct,compact,required=Solver.canSampleStrips(s.def)
    if direct then
        api.compact=compact
        -- The display callback can share this result only on an identical
        -- fixed sample. Substep buffers are recycled, never cache by address.
        -- Keep the resource and guard tables intact. Only the roots,
        -- active collider endpoints and rule inputs need live samples.
        local sources={}
        s.sampleSources,s.poseGroups=sources,{}
        for _,node in ipairs(s.def.sources) do
            if required[node] then
                sources[#sources+1]=node
                s.poseGroups[#sources]={node,bones={}}
            end
        end
        function api.targets(inputs,p)
            local targets=p.reference or {}
            p.reference=targets
            for _,n in ipairs(sources) do targets[n]=inputs[n] end
            guide(p,inputs,s.def.localBones,targets)
            return targets
        end
        return api
    end

    -- Independent chains with ordinary, short or unequal links still use
    -- their authored gains. Build their guided inputs once, outside the
    -- sequential parent/child program, and share them with an identical
    -- display sample only. Retain raw roots for teleport detection.
    function api.bindStreams(nodes,all)
        local order,roots={},{}
        for _,ch in ipairs(s.def.chains) do roots[ch.j[1][1][1]]=true end
        for _,b in ipairs(s.def.localBones) do
            if nodes[b[1]] then order[#order+1]=b end
        end
        local omit={}
        for id in pairs(nodes) do
            if not roots[id] then omit[id]=true end
        end
        s.poseGroups=selectPoseGroups(s.poseGroups,omit)
        if all or api.allDriven then
            -- Sources used solely by unreferenced body shapes need no
            -- transform on this clock. Preserve every authored rule input.
            local required={}
            for _,ch in ipairs(s.def.chains) do required[ch.j[1][1][1]]=true end
            for _,b in ipairs(s.def.localBones) do required[b[2]]=true end
            for _,rule in ipairs(s.def.rules) do
                for _,pair in ipairs(rule.inputs) do required[pair[1]],required[pair[2]]=true,true end
            end
            local profile=s.sim.profiles[1]
            for _,index in ipairs(profile.colliders) do
                local c=s.def.cols[index]
                required[c[1]],required[c[2]]=true,true
            end
            for _,bar in ipairs(profile.dynamic or {}) do
                if bar.facing then required[bar.facing[1]]=true end
            end
            local sources,groups={},{}
            for _,id in ipairs(s.def.sources) do
                if required[id] then
                    sources[#sources+1]=id
                end
            end
            for _,group in ipairs(s.poseGroups) do
                -- Swung roots still need their raw transform for the jump
                -- guard, anchor interpolation and fractional fixed ticks.
                if #group.bones>0 or required[group[1]] then groups[#groups+1]=group end
            end
            s.sampleSources,s.poseGroups=sources,groups
        end
        api.allStream=all
        -- Sampling is independent of the gain law. A complete stream needs
        -- no staged hierarchy, even with a swung root, a plane or a long mask.
        local sources=s.sampleSources or s.def.sources
        local function sampleTargets(p,inputs,fixed)
            if fixed then
                p.streamTargets=fixed.streamTargets
                return
            end
            local targets=p.reference or {}
            p.reference,p.streamTargets=targets,targets
            for i=1,#sources do
                local id=sources[i]
                targets[id]=inputs[id]
            end
            guide(p,inputs,order,targets)
        end
        if all then api.directInputs=sampleTargets
        else api.streamInputs=sampleTargets end
    end
    -- The sweep retains its previous endpoint frames. Copy only the authored
    -- collider mounts; immutable sampled animation remains shared.
    local mounts={}
    for _,c in ipairs(s.def.cols) do
        if bones[c[1]] then mounts[c[1]]=true end
        if bones[c[2]] then mounts[c[2]]=true end
    end
    if next(mounts) then
        function api.bindMounts(p)
            local list,seen={},{}
            local function keep(node)
                if mounts[node] and not seen[node] then
                    list[#list+1]=node;seen[node]=true
                end
            end
            for _,id in ipairs(p.colliders) do
                local c=s.def.cols[id];keep(c[1]);keep(c[2])
            end
            for _,bar in ipairs(p.dynamic or {}) do if bar.facing then keep(bar.facing[1]) end end
            if p.tails then
                for _,site in ipairs(p.tails.sites) do keep(site.ch.j[1][1][1]) end
            end
            p.garmentMounts=list
        end
        function api.colliderPose(p)
            if #p.garmentMounts==0 then return raw end
            -- Local mounts change when the garment publishes a solved transform.
            local view=setmetatable({},{__index=raw})
            for _,node in ipairs(p.garmentMounts) do view[node]={unpack(observed(node),1,7)} end
            return view
        end
    end
    function api.begin(inputs,shown)
        raw,pending=inputs,nil
        if api.allStream then return end
        for node in pairs(solved) do solved[node]=nil end
        if shown then
            for node,row in pairs(shown) do if row[4] then solved[node]=row end end
        end
    end
    function api.chain(states)
        frames,pending=states.garmentFrames,nil
        stage=(stage or 0)+1
        return frames
    end
    api.joint=joint
    function api.publish(node,row)
        if row and row[4] then solved[node]=row end
    end
    function api.finish(inputs,over)
        api.begin(inputs,over)
        for _,n in ipairs(s.def.sources) do output[n]=inputs[n] end
        for _,b in ipairs(s.def.localBones) do
            local n=b[1]
            if solved[n] then
                output[n]=solved[n]
            else
                local frame,q=posed(n,output[b[2]],true,output[n]~=inputs[n] and output[n] or nil)
                output[n]=frame
                if rules[n] then s.localRot[n]=q end
            end
        end
        return output
    end
    return api
end

local function writeDisplay(s,pose,over)
    if s.garment and not (s.garment.targets or s.garment.allDriven) then pose=s.garment.finish(pose,over) end
    -- A pose-only view has no simulation or display clock.
    local group=s.display and s.display.profiles[1].whole
    writePose(s,pose,over,nil,group)
end
-- Live groups must reach the current sample every frame. Carry only the
-- fraction of a *step count*, never simulation time: the substep ratios
-- below already cover the entire interval, including a fractional tick.
local function stepLive(s,pose,dt,fixed)
    local ticks=dt/fixed
    local budget=s.liveRemainder+ticks
    local steps=math.max(1,math.floor(budget+1e-7))
    s.liveRemainder=math.max(0,budget-steps)
    local ratio=math.max(.001,ticks/steps)
    if math.abs(ratio-1)<1e-7 then ratio=nil end
    if ratio~=s.sim.ratio then
        s.sim.ratio=ratio
        for _,states in ipairs(s.sim.profiles[1].chains) do states.timeRatio=ratio end
    end
    local solved
    if steps>1 and not s.subA then reserveSubsteps(s,pose) end
    for i=1,steps do
        local input=pose
        if i<steps then
            local scratch=s.lastFixed==s.subA and s.subB or s.subA
            input=interpolateInput(s.poseGroups,s.previous,pose,i/steps,scratch)
        end
        if s.sim.swing then solved=s.sim.swing(input,i==steps and s.sampledCols)
        else solved=Solver.step(s.sim,input,false,false) end
        s.lastFixed=input
    end
    s.previous=pose
    writeDisplay(s,pose,solved)
end
local function step(s,dt,scope)
    local pose=sample(s,scope)
    s.frameSample=pose
    if #s.def.chains==0 then
        if s.garment then s.previous=pose end
        writeDisplay(s,pose,{})
        return
    end
    local prev=s.previous
    local fixed=s.def.fixed_dt or 1/60;local reset=not prev or dt>fixed*8+1e-7
    if not reset then
        for i=1,#s.roots do
            local j=s.roots[i];local a,b=prev[j],pose[j]
            if (a[1]-b[1])^2+(a[2]-b[2])^2+(a[3]-b[3])^2>9 then reset=true;break end
        end
    end
    local aligned=not reset and scope and scope.components and s.def.links
        and dt==fixed and s.acc==0 and s.lastFixed==prev and s.garment and s.garment.allStream
    if aligned and Solver.followView(s,pose,scope) then
        writeDisplay(s,pose,s.shown)
        return
    end
    if s.sim and s.sim.live and not reset then
        return stepLive(s,pose,dt,fixed)
    end
    if reset then
        if s.sim then Solver.reset(s.sim);Solver.reset(s.display)
        else
            s.sim=Solver.new({s.def},false,s.clockGuard,s.garment)
            Solver.prepareSnapshots(s.sim)
            s.display=Solver.new({s.def},true,s.clockGuard,s.garment)
            Solver.bindIndependent(s)
            Solver.bindLive(s.sim)
            if s.frameBodies or s.def.sharedCols then
                s.sim.profiles[1].sampleState=s
                s.display.profiles[1].sampleState=s
            end
            if s.garment and s.garment.bindMounts then
                s.garment.bindMounts(s.sim.profiles[1]);s.garment.bindMounts(s.display.profiles[1])
            end
            s.positionSamples=s.sim.direct or s.sim.profiles[1].independentFrames
        end
        s.acc,s.liveRemainder=0,0
        s.nearTick=math.abs(dt-fixed)<=fixed*.125
        s.sim.profiles[1].frameRounds=2
        s.display.profiles[1].frameRounds=2
        Solver.componentTick(s.sim,scope,0)
        Solver.componentTick(s.display,scope,9)
        local solved=Solver.step(s.sim,pose,true)
        if s.sim.live and s.ordinary and not s.garment then
            Solver.prepareSwing(s.sim,s.ordinary)
        end
        s.current=anchorLocal(s,pose,solved,s.current);s.prior,s.older=nil,nil
        s.previous,s.lastFixed=pose,pose
        writeDisplay(s,pose,Solver.display(s.display,pose,solved,true,s.sim))
        return
    else
        local carry=s.acc;local time=carry+dt
        local steps=math.max(0,math.floor(time/fixed+1e-7))
        local nearTick=math.abs(dt-fixed)<=fixed*.125
        -- At a near-native render rate, borrow a nearly due first tick instead
        -- of bunching two on the next frame. Account for it in the signed
        -- remainder. Only this first tick can forecast the missing fraction
        -- of the animation interval; the display sweep always uses live poses.
        local borrow=steps==0 and not s.clockGuard.fixed and nearTick and s.nearTick and time>=fixed*.875
        if borrow then steps=1 end
        s.nearTick=nearTick
        s.acc=time-steps*fixed
        -- Reserve the final projection for the actual displayed sample.
        -- Complete earlier catch-up ticks before advancing their history.
        s.display.profiles[1].frameRounds=steps>0 and 1 or 2
        for j=1,steps do
            local fraction=(fixed*j-carry)/dt
            if not borrow then fraction=math.min(1,fraction) end
            local input=pose
            if fraction~=1 then
                if not s.subA then reserveSubsteps(s,pose) end
                local scratch=s.lastFixed==s.subA and s.subB or s.subA
                input=interpolateInput(s.poseGroups,prev,pose,fraction,scratch)
            end
            -- Earlier substeps publish only transforms consumed by another chain.
            -- Their contact and velocity history still advances on every tick.
            s.sim.profiles[1].frameRounds=j==steps and 1 or 2
            Solver.componentTick(s.sim,scope,j,j<steps or input~=pose)
            local solved=Solver.step(s.sim,input,false,true,j<steps-1)
            -- A borrowed tick is in the renderer's future. Retain the pair
            -- that would have been visible before it, in the same root frame.
            if j>=steps-1 then
                s.older,s.prior,s.current=s.prior,s.current,anchorLocal(s,input,solved,s.older)
            end
            s.lastFixed=input
        end
    end
    s.previous=pose
    local prior,current,phase=s.prior,s.current,s.acc/fixed
    if phase < -1e-7 and prior then prior,current,phase=s.older,prior,phase+1 end
    local shown=anchorWorld(s,pose,prior,current,phase)
    Solver.componentTick(s.display,scope,10)
    writeDisplay(s,pose,Solver.display(s.display,pose,shown,reset,s.lastFixed==pose and s.sim,dt))
    if aligned then
        local fixedGroup=s.sim.profiles[1].whole
        local output=s.display.profiles[1].whole
        if fixedGroup and output and output.outputMap and not output.borrowed and not fixedGroup.borrowed then
            scope.completed=scope.completed or {}
            scope.completed[output.signature]=s
        end
    end
end
return function(w,u,id,def,route,ordinary,selectRoute)
    local legNodes={}
    for _,name in ipairs({"l_thigh","r_thigh","l_knee","r_knee","l_foot","r_foot"}) do
        if U.has_node(u,name) then legNodes[U.node(u,name)]=true end
    end
    local function bindView(part)
        -- The direct sampler proves its own independence from local
        -- drivers. Only inspect native ancestry for the remaining views.
        local mode=route
        -- Free siblings retain the parent garment's tip rotation and
        -- display interpolation. Native V1 tips have a different rest pose.
        if selectRoute and (part.links or part.dynamic) and not Solver.canSampleStrips(part) then
            if part~=def then
                for _,entry in ipairs(part.dynamic or {}) do
                    if ordinary.sweptBar(entry,part.cols[entry[1]]) then part.contactSolver=true end
                end
            end
            mode=selectRoute(u,part)
        end
        local state=newPoseState(w,u,id,part,step,mode)
        -- A leg hit locks borrowing only for this view's two clocks.
        state.clockGuard,state.ordinary={},ordinary
        for i,col in ipairs(part.cols) do
            state.clockGuard[i]=legNodes[col[1]] or legNodes[col[2]]
        end
        if mode=="garment" then state.garment=garmentProgram(state) end
        return state
    end
    local views=Solver.contactViews(def,selectRoute and u)
    if not views then return bindView(def) end
    local states,bodies={},{}
    for i,part in ipairs(views) do
        states[i]=bindView(part)
        states[i].frameBodies=bodies
        states[i].deferUpdate=i<#views
    end
    return {w=w,u=u,id=id,def=def,step=stepViews,views=states,viewInputs={},frameBodies=bodies}
end
