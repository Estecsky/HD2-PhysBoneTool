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
        if vd ~= 0 then
            cut1, cut2 = clamp(-v0/vd, 0, 1), clamp((1-v0)/vd, 0, 1)
            if cut1 > cut2 then cut1, cut2 = cut2, cut1 end
        end
    end
    local t, v, nx, ny, nz, gap = 0, 0, 0, 0, 0, math.huge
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
                t, v, nx, ny, nz, gap = s, body, x, y, z, g
            end
        end
        if hi == 1 then break end
        lo = hi
    end
    local n2 = nx*nx + ny*ny + nz*nz
    if n2 > tiny2 then
        local inv = 1/sqrt(n2)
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
    local uniformCapsule=capsule and ra==rb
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
        if uniformCapsule then
            if not startAX then
                startAX,startAY,startAZ=a[1],a[2],a[3]
                deltaAX,deltaAY,deltaAZ=an[1]-startAX,an[2]-startAY,an[3]-startAZ
                startBX,startBY,startBZ=b[1],b[2],b[3]
                deltaBX,deltaBY,deltaBZ=bn[1]-startBX,bn[2]-startBY,bn[3]-startBZ
                startBodyX,startBodyY,startBodyZ=c[1],c[2],c[3]
                deltaBodyX,deltaBodyY,deltaBodyZ=cn[1]-startBodyX,cn[2]-startBodyY,cn[3]-startBodyZ
                startAxisX,startAxisY,startAxisZ=c[4],c[5],c[6]
                deltaAxisX,deltaAxisY,deltaAxisZ=ux-startAxisX,uy-startAxisY,uz-startAxisZ
                startRadius,deltaRadius=c[8],radius-c[8]
            end
            local x,y,z=startAX+deltaAX*time,startAY+deltaAY*time,startAZ+deltaAZ*time
            local px,py,pz=x-(startBodyX+deltaBodyX*time),y-(startBodyY+deltaBodyY*time),z-(startBodyZ+deltaBodyZ*time)
            local lx,ly,lz=startAxisX+deltaAxisX*time,startAxisY+deltaAxisY*time,startAxisZ+deltaAxisZ*time
            local axis2=lx*lx+ly*ly+lz*lz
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

local function collider_points(profile,poses,fixed,historyOnly)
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
    for _,n in ipairs(profile.colliders) do
        local s=profile.def.cols[n]
        local c=profile.cols[n]
        c[1],c[2],c[3]=point(poses[s[1]],s[3],s[4],s[5])
        c[8]=s[9];c[9]=s[10];c.inside=s[11]
        if c[9]==2 then
            c[4],c[5],c[6]=direction(rotate(poses[s[1]],s[6],s[7],s[8]))
        else
            if c[9]==0 then c[4],c[5],c[6]=0,0,0
            else
                local bx,by,bz=point(poses[s[2]],s[6],s[7],s[8])
                c[4],c[5],c[6]=bx-c[1],by-c[2],bz-c[3]
            end
            if c.inside then
                local len=c[4]^2+c[5]^2+c[6]^2
                c[7]=len>1e-12 and 1/len or 0
            else
                Contacts.prepare(profile.previousPose,poses,s,profile.oldCols[n],c)
                c.rootX=nil
                local pieces=c.arcSamples and #c.arcSamples+1 or 1
                c.contactPad=c.sweepPadding*(pieces*pieces+2)+1e-6
                c.worldRoundoff=(abs(c[1])+abs(c[2])+abs(c[3]))*1e-12
                if not historyOnly then updateColliderBounds(profile,n,c.bounds) end
            end
        end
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
            local function edge(i,j,band)
                edges[#edges+1]={a[i],b[j],ja[i][1][1],jb[j][1][1],
                    1-.8*band,1+.8*band,i>1,j>1}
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
                    local other=p.def.chains[peer].j
                    for i=ch.root_swing and 1 or 2,#ch.j do
                        local j=i<#ch.j and i+1 or i-1
                        frames[#frames+1]={chains[ci][i],chains[ci][j],chains[peer][i],chains[peer][j],
                            ch.j[i][1][1],ch.j[j][1][1],other[i][1][1],other[j][1][1]}
                    end
                end
            end
        else
            row.ja,row.jb,row.offset=ja,jb,{}
        end
    end
end

-- Rest distances can change under a pose driver. Resolve them once per pose.
-- A display sample may reuse its fixed counterpart only for identical deltas.
local function prepareLinks(p,poses,fixed)
    if not p.links then bindLinks(p) end
    local shared=fixed and fixed.links
    for i=1,#p.links do
        local link=p.links[i]
        local edges=link.edges
        if edges then
            local previous=shared and shared[i].edges
            for n=1,#edges do
                local edge=edges[n]
                local a,b=poses[edge[3]],poses[edge[4]]
                local x,y,z=b[1]-a[1],b[2]-a[2],b[3]-a[3]
                local prior=previous and previous[n] or edge
                local r
                if prior.rx==x and prior.ry==y and prior.rz==z then
                    r=prior.length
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

local function linkProjection(link,poses,gain)
    local a,b=link.a,link.b
    local edges=link.edges
    local strength,limit=gain or link.strength,link.limit
    if not edges then
        local bx,by,bz=averageDisplacement(b,link.jb,poses)
        local ax,ay,az=averageDisplacement(a,link.ja,poses)
        local x,y,z=bx-ax,by-ay,bz-az
        local length=sqrt(x*x+y*y+z*z)
        if length<1e-8 then return 0 end
        local gain=min(strength,limit/length)
        x,y,z=x*gain,y*gain,z*gain
        local offset=link.offset
        offset[1],offset[2],offset[3]=x,y,z
        local count=#a+#b-2
        for i=2,#a do shift(a[i],offset,(#b-1)/count) end
        for i=2,#b do shift(b[i],offset,-(#a-1)/count) end
        return sqrt(x*x+y*y+z*z)
    end
    local residual=0
    local segmentVisits=link.segmentVisits
    for i=1,#edges do
        local edge=edges[i]
        local left,right=edge[1],edge[2]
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
            dx,dy,dz=dx*inv*amount,dy*inv*amount,dz*inv*amount
            if moveA then
                left[1],left[2],left[3]=left[1]+dx,left[2]+dy,left[3]+dz
                if left.revision then left.revision=left.revision+1 end
            end
            if moveB then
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

local function stripFrames(p,poses,over,publish)
    local rows=p.stripRows
    if not rows then return end
    local q=p.stripRotation
    if not q then q={0,0,0};p.stripRotation=q end
    for n=1,#rows do
        local row=rows[n]
        local src=poses[row[5]]
        local rx,ry,rz,ux,uy,uz=stripAxes(src,poses[row[6]],poses[row[7]],poses[row[8]],0,1,0)
        local sx,sy,sz,vx,vy,vz=stripAxes(row[1],row[2],row[3],row[4],rx,ry,rz)
        if publish then
            if not (ux and vx) then return false end
            local out,point=over[row[5]],row[1]
            out[1],out[2],out[3]=point[1],point[2],point[3]
        end
        if ux and vx then
            q[4],q[5],q[6],q[7]=swing(rx,ry,rz,sx,sy,sz)
            local x,y,z=rotate(q,ux,uy,uz)
            local twist=sx*(y*vz-z*vy)+sy*(z*vx-x*vz)+sz*(x*vy-y*vx)
            local half=.5*math.atan2(twist,x*vx+y*vy+z*vz)
            local sine=math.sin(half)
            multiply(q,sx*sine,sy*sine,sz*sine,math.cos(half),q)
            multiply(over[row[5]],q[4],q[5],q[6],q[7],src)
        end
    end
    return true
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
    local selected={}
    if p.display and p.dynamicOnly then
        for _,index in ipairs(p.def.tailRecovery or {}) do
            local states=p.authoredChains[index]
            if states then selected[states]=true end
        end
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
                   hits={},bodies=entry[3] or {},a={},b={},lastA={},lastB={},p=p,
                   nearby={},nearBodies={},bounds={},observed={},included={},setVersion=0}
        bar.facing=entry[4]
        bar.atJoints=c[10]~=2 and c[3]==0 and c[4]==0 and c[5]==0 and
            (c[10]==0 or c[6]==0 and c[7]==0 and c[8]==0)
        if not bar.atJoints then
            p.dynamicRotation=true
            local function requireFrame(owner)
                local chain=owner.dynamicChain
                chain.groupFrames=chain.groupFrames or {}
                chain.groupFrames[owner.dynamicIndex]=true
            end
            if c[3]~=0 or c[4]~=0 or c[5]~=0 or c[10]==2 then requireFrame(bar.ownerA) end
            if c[10]==1 and (c[6]~=0 or c[7]~=0 or c[8]~=0) then requireFrame(bar.ownerB) end
        end
        if #bar.hits>0 or #entry[2]>0 then p.fastBody=false end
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
        for _,node in ipairs(entry[2]) do
            local point=p.nodes[node]
            bar.hits[#bar.hits+1]=point
            local k=point.state
            if not k.watch then
                k.watch={}
                p.dynamicWatch[#p.dynamicWatch+1]=k
            end
            k.watch[#k.watch+1]=bar
        end
        local target=#bar.bodies==1 and p.def.cols[bar.bodies[1]]
        bar.relax=p.dynamicOnly and (selected[bar.ownerA.dynamicChain] or selected[bar.ownerB.dynamicChain]) and c[10]==1 and not bar.atJoints and
                  bar.ownerA~=bar.ownerB and #bar.hits==0 and target and target[10]~=2 and not target[11]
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
    local x,y,z=rotate(over[c[1]],c[3],c[4],c[5])
    a[1],a[2],a[3]=ownerA[1]+x,ownerA[2]+y,ownerA[3]+z
    if c[10]==0 then
        b[1],b[2],b[3]=a[1],a[2],a[3]
    elseif c[10]==1 then
        x,y,z=rotate(over[c[2]],c[6],c[7],c[8])
        b[1],b[2],b[3]=ownerB[1]+x,ownerB[2]+y,ownerB[3]+z
    else
        b[1],b[2],b[3]=rotate(over[c[1]],c[6],c[7],c[8])
    end
end

-- A nearby list is valid until an endpoint or an eligible particle leaves
-- its padded interval. Refit only the affected intervals; a particle moved
-- by an earlier bar can therefore enter a later bar's candidate list.
local function updateDynamicPoint(p,s)
    local x,y,z=s[1],s[2],s[3]
    if s.bx and abs(x-s.bx)<=.015 and abs(y-s.by)<=.015 and abs(z-s.bz)<=.015 then return end
    s.bx,s.by,s.bz=x,y,z
    if not s.watch then return end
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
    if rebuild or bar.stale then
        bar.stale=nil
        bar.setVersion=bar.setVersion+1
        local near=bar.nearby
        local all=bar.shape[10]==2 or bar.shape[11]
        local count=0
        for i,point in ipairs(bar.hits) do
            local k,margin=point.state,point.radius+.015
            if all or (k.bz>=lz-margin and k.bz<=hz+margin and k.bx>=lx-margin and k.bx<=hx+margin and
                        k.by>=ly-margin and k.by<=hy+margin) then
                count=count+1;near[count]=i;bar.included[k]=bar.setVersion
            end
        end
        for i=count+1,#near do near[i]=nil end
    end
    if rebuild or bar.bodyGeneration~=p.generation then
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
    if chain.tailSite and s.dynamicIndex>=#chain-2 then
        chain.tailTouched=true
        if p.tailClock and x*x+y*y+z*z>1e-14 then chain.lastTailContact=p.tailClock end
    end
    chain.dynamicDirty=min(chain.dynamicDirty or s.dynamicIndex,s.dynamicIndex)
    if s.watch then updateDynamicPoint(p,s) end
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
    if arc then
        local parent=s.dynamicChain[s.dynamicIndex-1]
        if bar.atJoints and bar.ownerA.dynamicChain~=bar.ownerB.dynamicChain then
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

-- The segment Jacobian distributes the correction by the actual contact
-- parameter. A capsule rigidly attached to one joint has just one owner.
local function pushDynamic(bar,t,nx,ny,nz,depth,target)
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
        -- A contact close to a pinned endpoint has little leverage.
        if wa>0 then amount=min(amount,(first.animation or first).length/wa) end
        if wb>0 then amount=min(amount,(second.animation or second).length/wb) end
    end
    if target then translateNode(target,-nx*amount,-ny*amount,-nz*amount,bar.p) end
    local arc=not target and bar.p.dynamicOnly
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

local function dynamicParticles(bar)
    local c,a,b=bar.shape,bar.a,bar.b
    local worst=0
    local near,cursor,last=bar.nearby,1,0
    while true do
        local index=near and near[cursor] or (not near and last+1)
        if not index or index>#bar.hits then break end
        last,cursor=index,cursor+1
        local particle=bar.hits[index]
        local s=particle.state
        local x,y,z=s[1]-a[1],s[2]-a[2],s[3]-a[3]
        if c[10]==2 then
            local gap=x*b[1]+y*b[2]+z*b[3]-particle.radius
            if gap<0 then worst=max(worst,pushDynamic(bar,0,-b[1],-b[2],-b[3],-gap,s)) end
        else
            local dx,dy,dz=b[1]-a[1],b[2]-a[2],b[3]-a[3]
            local l2=dx*dx+dy*dy+dz*dz
            local t=l2>1e-14 and clamp((x*dx+y*dy+z*dz)/l2,0,1) or 0
            x,y,z=x-t*dx,y-t*dy,z-t*dz
            local d2=x*x+y*y+z*z
            local inside=c[11]
            local radius=inside and max(0,c[9]-particle.radius) or c[9]+particle.radius
            if (inside and d2>radius*radius) or (not inside and d2<radius*radius) then
                local distance=sqrt(d2)
                if distance>1e-9 then x,y,z=x/distance,y/distance,z/distance
                else
                    local normal=orthogonal(unit({dx,dy,dz},{0,1,0}))
                    x,y,z=normal[1],normal[2],normal[3]
                end
                local sign=inside and 1 or -1
                worst=max(worst,pushDynamic(bar,t,sign*x,sign*y,sign*z,sign*(distance-radius),s))
            end
        end
        -- Finish this bar in authored order after the first correction.
        -- Its moving endpoints can now reach a previously excluded particle.
        if worst>0 then near=nil end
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
    if bar.relax and bar.p.fastBody and not sweep and depth>1e-6 then
        local previous=witness.lastDepth
        local pass=bar.p.groupPass
        if witness.contactCycle==bar.p.dynamicCycle and witness.contactPass==pass-1 and previous and depth<previous*.75 and
           x*witness.cx+y*witness.cy+z*witness.cz>.9999 and abs(t-witness.ct)<.01 then
            -- Estimate the lost normal reach from two consecutive projections of this
            -- same offset capsule. Relax only a small residual with a stable witness.
            if witness.stable and depth<.001 then
                depth=depth+min(.00025,depth*max(0,min(1,witness.lastApplied/(previous-depth)-1)))
            end
            witness.stable=true
        else
            witness.stable=false
        end
        witness.lastApplied=depth
        witness.lastDepth,witness.contactPass,witness.contactCycle=-gap,pass,bar.p.dynamicCycle
        witness.cx,witness.cy,witness.cz,witness.ct=x,y,z,t
    end
    return pushDynamicBody(bar,col,t,x,y,z,depth)
end

local function rememberDynamic(p,over)
    if p.dynamic then
        for _,bar in ipairs(p.dynamic) do dynamicEndpoints(bar,over,bar.lastA,bar.lastB) end
    end
end

-- At a fixed body pose a clear bar needs no further projection until an
-- owner, a nearby particle or the membership of its padded bounds changes.
-- An out-of-band particle cannot enter those bounds without changing the
-- generation. Offset shapes also depend on bone orientations.
local function unchangedBar(bar,cycle)
    if bar.cycle~=cycle or bar.stale then return false end
    if not bar.atJoints and (bar.frameA~=bar.ownerA.dynamicChain.dynamicVersion or
                              bar.frameB~=bar.ownerB.dynamicChain.dynamicVersion) then return false end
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
           not bar.atJoints and (bar.frameA~=a.dynamicChain.dynamicVersion or bar.frameB~=b.dynamicChain.dynamicVersion) then
            dynamicEndpoints(bar,over,bar.a,bar.b)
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
        dynamicEndpoints(bar,over,bar.a,bar.b)
        dynamicNear(bar,sweep)
        local moved=#bar.hits>0 and dynamicParticles(bar) or 0
        residual=max(residual,moved)
        local active=moved>0
        if not (bar.ownerA.pinned and bar.ownerB.pinned) then
            if moved>0 then dynamicNear(bar,sweep) end
            local near,cursor,last=bar.nearBodies,1,0
            while true do
                local index=near and near[cursor] or (not near and last+1)
                if not index or index>#bar.bodies then break end
                last,cursor=index,cursor+1
                local id=bar.bodies[index]
                moved=dynamicBody(bar,p.cols[id],p.oldCols[id],sweep,bar.witnesses[id])
                if moved>0 then active=true;near=nil;residual=max(residual,moved) end
            end
        end
        if p.dynamicOnly then
            if active then bar.cycle=nil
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
            if def.dynamic then bindDynamic(p) end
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
        if p.independentFrames then
            for _,bar in ipairs(p.dynamic) do
                if not bar.atJoints and bar.shape[10]==1 then
                    for _,owner in ipairs({bar.ownerA,bar.ownerB}) do
                        local chain=owner.dynamicChain
                        chain.groupFrames=chain.groupFrames or {}
                        chain.groupFrames[owner.dynamicIndex]=true
                    end
                end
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
    for _,p in ipairs(obj.profiles) do
        p.previousPose=nil
        for _,idx in ipairs(p.colliders) do p.fat[idx][1]=nil end
        for _,states in ipairs(p.chains) do
            states.tailTouched=nil
            states.lastTailContact=nil
            if states.tailSite then states.tailSite.previous=nil end
            if p.tails then p.tails.applied=nil end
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

local function resolveEdges(ch,states,p,reset,revisit,carry)
    if not revisit then states.tick=states.tick+1 end
    if #states.groups==0 then return end
    local contacts=activeContacts(states,p)
    if #contacts==0 then return end
    for i=1,#contacts do
        if not revisit or contacts[i].tick~=states.tick then preparePair(contacts[i],states,p,reset or revisit) end
    end
    local iterations=revisit and 3 or 16
    for iteration=1,iterations do
        local first,dirty=#states+1,#states+1
        for j=1,#contacts do
            local pair=contacts[j]
            local a,b=pair.a,pair.b
            if iteration==1 or pair.testA~=a.revision or pair.testB~=b.revision then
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
                        peak=pushEdge(a,b,pair.s,pair.x,pair.y,pair.z,-gap,true)
                        if peak>0 then impactT,impactU,nx,ny,nz=pair.s,pair.u,pair.x,pair.y,pair.z end
                    end
                elseif c.inside then
                    local dx,dy,dz=b[1]-c[1],b[2]-c[2],b[3]-c[3]
                    local t=max(0,min(1,(dx*c[4]+dy*c[5]+dz*c[6])*c[7]))
                    dx,dy,dz=dx-t*c[4],dy-t*c[5],dz-t*c[6]
                    local d=sqrt(dx*dx+dy*dy+dz*dz)
                    local depth=d-max(0,c[8]-rb)
                    if depth>1e-7 then
                        peak=pushEdge(a,b,1,-dx/d,-dy/d,-dz/d,depth,false)
                    end
                elseif c[9]==2 then
                    -- Signed distance to a plane is affine along a tapered edge.
                    -- Existing node masks retain ownership of the endpoint checks.
                    local depth=rb+c[8]-(b[1]-c[1])*c[4]-(b[2]-c[2])*c[5]-(b[3]-c[3])*c[6]
                    peak=max(peak,pushEdge(a,b,1,c[4],c[5],c[6],depth,false))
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
                            local push=pushEdge(a,b,pair.s,pair.x,pair.y,pair.z,-gap,pair.moveParent)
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
        -- A cone or an opposing contact can exactly undo a projection. Stop
        -- iterating once the fitted pose no longer moves in that case.
        if not fitChain(ch,states,first,true) then states.unchecked=true;break end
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
        if first==last or tip.animation or (published and published[last-1]) then
            local parent=states[last-1]
            local ax,ay,az=tip.ux,tip.uy,tip.uz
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
local function tailSetup(p,selection)
    local sites={}
    local affected={}
    local attachment={}
    for _,ch in ipairs(p.order) do if ch.attach then attachment[ch.attach]=true end end
    for _,index in ipairs(selection) do
        local ch,ss=p.def.chains[index],p.authoredChains[index]
        if ss and #ss>=3 then
            local n=#ss
            -- The two-link construction has no authored angular-limit solve.
            if ch.j[n][4]<=-1 and ch.j[n-1][4]<=-1 and not ch.j[n][11] and not ch.j[n-1][11] and
               not attachment[ss[n].node] and not attachment[ss[n-1].node] and not attachment[ss[n-2].node] then
                local site={states=ss,ch=ch,a=ss[n-2],b=ss[n-1],c=ss[n],oldB={},oldC={}}
                sites[#sites+1]=site
                ss.tailSite=site
                affected[site.a],affected[site.b],affected[site.c]=true,true,true
            end
        end
    end
    local checks={}
    local function add(a,b,bodies,ra,rb,bar)
        checks[#checks+1]={a=a,b=b,bodies=bodies,ra=ra,rb=rb,bar=bar,oldA={},oldB={},newA={},newB={},gaps={}}
    end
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
                        add(a,b,bodies,a.r,b.r)
                    end
                    bodies[#bodies+1]=group.collider
                end
            end
        end
    end
    local particles={}
    for _,bar in ipairs(p.dynamic) do
        local attached=affected[bar.ownerA] or affected[bar.ownerB]
        if attached then
            if bar.shape[10]==2 or bar.shape[11] then return end
            add(nil,nil,bar.bodies,bar.shape[9],bar.shape[9],bar)
        end
        for _,node in ipairs(bar.hits) do
            if attached or affected[node.state] then
                if bar.shape[10]==2 or bar.shape[11] then return end
                particles[#particles+1]={bar=bar,target=node.state,radius=bar.shape[9]+node.radius,
                    oldA={},oldB={},oldTarget={},newA={},newB={}}
            end
        end
    end
    for _,item in ipairs(checks) do
        for _,id in ipairs(item.bodies) do
            local shape=p.def.cols[id]
            if shape[10]==2 or shape[11] then return end
        end
    end
    return {sites=sites,checks=checks,particles=particles}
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
local function tailEndpoints(item,over,a,b)
    if item.bar then dynamicEndpoints(item.bar,over,a,b)
    else tailCopy(a,item.a);tailCopy(b,item.b) end
end
local function validTail(p,items,over,pad)
    for index,v in ipairs(items) do
        local a,b=v.newA,v.newB
        tailEndpoints(v,over,a,b)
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
        dynamicEndpoints(v.bar,over,a,b)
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
local function publishOffsetFrames(ch,states,poses,over,first)
    local frames=states.groupFrames
    if not frames then return end
    local last=#states
    for n=max(first-1,ch.root_swing and 1 or 2),last-1 do
        if frames[n] or n==last-1 and ch.root_swing and frames[last] then
            local parent,child=states[n],states[n+1]
            local f=child.animation or child
            local ax,ay,az=f.ux,f.uy,f.uz
            local x,y,z=direction(child[1]-parent[1],child[2]-parent[2],child[3]-parent[3],ax,ay,az)
            local i,j,k,w=swing(ax,ay,az,x,y,z)
            if frames[n] then multiply(over[parent.node],i,j,k,w,poses[parent.node]) end
            if n==last-1 and ch.root_swing and frames[last] then multiply(over[child.node],i,j,k,w,poses[child.node]) end
        end
    end
end
local function recoverTails(p,poses,over,dt)
    local data=p.tails
    if not data then return end
    local active=false
    for _,site in ipairs(data.sites) do
        local goal=(site.states.garmentFrames or site.states.branch or poses)[site.c.node]
        local c=site.c
        local dx,dy,dz=c[1]-goal[1],c[2]-goal[2],c[3]-goal[3]
        site.try=site.states.tailTouched and dx*dx+dy*dy+dz*dz>1e-6
        if site.try then tailCopy(site.oldB,site.b);tailCopy(site.oldC,c);active=true end
    end
    if not active then return end
    for _,v in ipairs(data.checks) do
        tailEndpoints(v,over,v.oldA,v.oldB)
        for _,id in ipairs(v.bodies) do v.gaps[id]=nil end
    end
    for _,v in ipairs(data.particles) do
        dynamicEndpoints(v.bar,over,v.oldA,v.oldB)
        tailCopy(v.oldTarget,v.target);v.gap=nil
    end
    local accepted=false
    local fraction=min(1,(data.applied or 0)+2.5*dt)
    for attempt=1,7 do
        for _,site in ipairs(data.sites) do
            if site.try then
                if not tailTrial(site,(site.states.garmentFrames or site.states.branch or poses)[site.c.node],fraction) then
                    tailCopy(site.b,site.oldB);tailCopy(site.c,site.oldC)
                end
                -- Candidate geometry reads positions from states. Only offset
                -- shapes consume a rotation before this trial has been accepted.
                publishOffsetFrames(site.ch,site.states,site.states.garmentFrames or site.states.branch or poses,over,#site.states-1)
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
            writeOverrides(site.ch,site.states,poses,over)
        end
    end
    data.applied=accepted and fraction or 0
    if accepted then
        for _,item in ipairs(data.checks) do
            local bar=item.bar
            if bar then dynamicEndpoints(bar,over,bar.lastA,bar.lastB) end
        end
    end
end

-- For point-only chains, fit, verify the cached candidate bounds and publish
-- an optional position snapshot in the same pass. A push invalidates the snapshot.
-- Anisotropic cones, inside/plane colliders and swept edges use the full solver.
local function fitPoints(states,over)
    local prev=states[1]
    local px,py,pz=prev[1],prev[2],prev[3]
    local inside=#states.groups>0 and not states.unchecked and px>=prev.minX and px<=prev.maxX and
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
local function revisitPoints(ch,states,p,inside,limit)
    local contacts=inside and states.active or activeContacts(states,p)
    local pushed=false
    for iteration=1,limit or 3 do
        local first,dirty=#states+1,#states+1
        for i=1,#contacts do
            local pair=contacts[i]
            if pair.tick~=states.tick then preparePair(pair,states,p,true) end
            local a,b=pair.a,pair.b
            if iteration==1 or pair.testA~=a.revision or pair.testB~=b.revision then
                pair.testA,pair.testB=a.revision,b.revision
                local c,rb=pair.body,pair.rB
                local peak=0
                if pair.pointV then
                    pushed=true
                    peak=projectImpact(a,b,c,1,pair.pointV,pair.px,pair.py,pair.pz,rb,rb,false)
                end
                local x,y,z=b[1],b[2],b[3]
                if peak==0 and pair.tipRevision==b.revision then
                    if pair.tipGap < -1e-7 then
                        pushed=true
                        peak=pushEdge(a,b,1,pair.tipNX,pair.tipNY,pair.tipNZ,-pair.tipGap,false)
                    end
                elseif not pair.plane or x*pair.sepX+y*pair.sepY+z*pair.sepZ<=pair.plane then
                    local box=c.box
                    if x+rb>=box[1] and x-rb<=box[4] and y+rb>=box[2] and y-rb<=box[5] and z+rb>=box[3] and z-rb<=box[6] then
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
                    b.revision=b.revision+1
                    if pair.node<dirty then dirty=pair.node end
                    if peak>1e-7 and pair.node<first then first=pair.node end
                end
            end
        end
        if first>#states then states.unchecked=dirty<=#states;break end
        if not fitChain(ch,states,first,true) then states.unchecked=true;break end
        activeContacts(states,p,dirty)
    end
    return pushed
end

-- Attachments, rotating mounts and driven roots can consume another chain's
-- output during the next pass. Only independent position constraints can wait.
local function independentLinks(p,over)
    if p.def.nested or p.dynamicRotation then return false end
    local driven={}
    for _,ch in ipairs(p.order) do
        if ch.attach then return false end
        for i=ch.root_swing and 1 or 2,#ch.j do
            local node=ch.j[i][1][1]
            if driven[node] then return false end
            driven[node]=true
        end
    end
    for _,ch in ipairs(p.order) do
        if not ch.root_swing and (driven[ch.j[1][1][1]] or over[ch.j[1][1][1]]) then return false end
    end
    return true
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
        for _,k in ipairs(states) do owner[k]=i end
    end
    for _,link in ipairs(p.def.links) do
        join(link[1],link[2])
        for _,cap in ipairs(link[6]) do
            for _,id in ipairs(cap[3]) do join(link[1],owner[p.nodes[id].state]) end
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
        local group=byRoot[root(row.source[1])]
        group.links[#group.links+1]=row
    end
    for _,bar in ipairs(p.activeDynamic or {}) do
        byRoot[root(owner[bar.ownerA])].feedback=true
    end
    p.islands=groups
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
    local fitted,partial=false,false
    for pass=1,16 do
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
        if p.dynamic then
            residual=max(residual,projectDynamic(p,over,pass==1 and not reset and sweptImpact))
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
                    if not quiet or not states.stable then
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
                        if pass<16 and (pushed or not states.pointContacts) then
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
    end
    if fitted then
        for n,ch in ipairs(p.order) do
            local states=p.chains[n]
            local first=ch.root_swing and 1 or 2
            if partial then
                for i=first,#states do
                    local k=states[i]
                    local out=over[k.node]
                    k.savedX,k.savedY,k.savedZ=k[1],k[2],k[3]
                    k[1],k[2],k[3]=out[1],out[2],out[3]
                end
            end
            writeOverrides(ch,states,poses,over)
            if partial then
                for i=first,#states do
                    local k=states[i]
                    k[1],k[2],k[3]=k.savedX,k.savedY,k.savedZ
                end
            end
        end
    end
    stripFrames(p,poses,over)
    rememberDynamic(p,over)
end

-- A short, compensated solve is suitable for compliant strips. Preserve the
-- full sweep for rigid links, displacement links and inter-chain capsules.
local function compliantStrips(def)
    if not def.links or def.nested then return false end
    for _,link in ipairs(def.links) do
        if not link[5] or #link[6]>0 then return false end
        -- Two free joints can flip between contact branches in a squeeze.
        -- A gain below 1e-5 is already sub-micrometre on a 10 cm error.
        -- Above 25%, four compounded passes already reach the gain cap.
        if #def.chains[link[1]].j<=3 or link[4]<=1e-6 or link[3]<=1e-5 or link[3]>.25 then
            return false
        end
    end
    return true
end

-- Only a forest rooted entirely in animation space can publish positions
-- without provisional rotations. Other rigs keep the staged garment program.
function M.canSampleStrips(def)
    if not compliantStrips(def) then return false end
    local external,bones,owned={},{},{}
    for _,id in ipairs(def.sources) do external[id]=true end
    for _,bone in ipairs(def.localBones) do
        local id,parent=bone[1],bone[2]
        if bone[7] or external[id] or bones[id] or not (external[parent] or bones[parent]) then return false end
        bones[id]=parent
    end
    for _,rule in ipairs(def.rules) do
        if external[rule.target] then return false end
        for _,input in ipairs(rule.inputs) do
            if not external[input[1]] or not external[input[2]] then return false end
        end
    end
    local function animated(index)
        local c=def.cols[index]
        return external[c[1]] and (c[10]~=1 or external[c[2]])
    end
    for _,ch in ipairs(def.chains) do
        local parent=ch.j[1][1][1]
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
    for _,bar in ipairs(def.dynamic or {}) do
        local c=def.cols[bar[1]]
        if c[10]==2 or c[3]~=0 or c[4]~=0 or c[5]~=0 then return false end
        if c[10]==1 and (c[6]~=0 or c[7]~=0 or c[8]~=0) then return false end
        if bar[4] and not external[bar[4][1]] then return false end
        for _,index in ipairs(bar[3] or {}) do
            if not animated(index) then return false end
        end
    end
    return true
end

-- Combine the attenuation of sixteen small corrections into fewer passes.
-- The cap keeps adjacent edges from overcorrecting a shared point. A reset
-- still uses the authored strengths and the full initialization schedule.
local function prepareStrips(p)
    if not p.islands then bindIslands(p) end
    local movable,links={},{}
    -- Longer strips propagate an endpoint displacement through more joints.
    -- Budget per connected component so a short strip cannot slow another.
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
                local passes=p.display and 2 or min(8,max(6,longest))
                p.stripPasses=max(p.stripPasses,passes)
                for _,row in ipairs(group.links) do
                    row.passes=passes
                    row.combined=min(.68,1-(1-row.source[3])^(16/passes))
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
    local passes=p.stripPasses
    for pass=1,16 do
        local peak=0
        if pass<=passes then
            for i=1,#links do
                local row=links[i]
                if pass<=row.passes then
                    local residual=linkProjection(row,poses,row.combined)
                    if residual>0 then
                        row.a.linkMoved,row.b.linkMoved=row.passes,row.passes
                        if residual>peak then peak=residual end
                    end
                end
            end
        end
        -- Bars still get a swept first visit and their own convergence budget.
        -- Only their dirty suffixes continue after strip relaxation finishes.
        local dynamic=p.dynamic and projectDynamic(p,over,pass==1 and sweptImpact) or 0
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
                        revisitPoints(ch,states,p,inside,states.linkMoved==pass and 9 or 3)
                    end
                else
                    fitChain(ch,states,first)
                    resolveEdges(ch,states,p,false,true)
                end
                states.linkMoved,states.dynamicDirty=nil,nil
            end
        end
        -- Stop at one micrometre of link correction and 0.01 mm at a bar.
        if peak<1e-6 and dynamic<1e-5 then break end
        if pass>=passes and not p.dynamic then break end
    end
    if not positionsOnly then
        -- Strip frames replace swing rotations, except when a width collapses.
        -- Reconstruct the ordinary fallback only for that exceptional pose.
        for n=1,#p.chains do
            local states=p.chains[n]
            if not states.strip then writeOverrides(p.order[n],states,poses,over) end
        end
        if not stripFrames(p,poses,over,true) then
            for n=1,#p.chains do
                local states=p.chains[n]
                if states.strip then writeOverrides(p.order[n],states,poses,over) end
            end
            stripFrames(p,poses,over)
        end
    end
    rememberDynamic(p,over)
end

-- A complete set of independent chains with external rule inputs needs no
-- provisional rotations. Build the guided pose once for both clocks.
local function directStep(obj,raw,reset)
    local p=obj.profiles[1]
    local targets=obj.garment.targets(raw)
    p.targets=targets
    collider_points(p,raw)
    for n=1,#p.chains do
        local ch,states=p.order[n],p.chains[n]
        states.garmentFrames=targets
        integrate(ch,states,targets,obj.overrides,reset)
        resolveEdges(ch,states,p,reset,false,not reset)
        if reset then writeOverrides(ch,states,targets,obj.overrides) end
    end
    prepareLinks(p,targets)
    if reset then
        solveIslands(p,targets,obj.overrides,true)
        for _,states in ipairs(p.chains) do states.dynamicDirty=nil end
    else
        solveStrips(p,targets,obj.overrides,true)
    end
    return reset and obj.overrides or obj.direct
end

local function directDisplay(obj,raw,over,reset,sameSample)
    local p=obj.profiles[1]
    local fixed=sameSample and sameSample.profiles[1]
    collider_points(p,raw,fixed)
    local targets=fixed and fixed.targets or obj.garment.targets(raw)
    for n=1,#p.chains do
        local ch,states=p.order[n],p.chains[n]
        states.garmentFrames=targets
        local base=fixed and fixed.chains[n]
        for j=1,#states do
            local k=states[j]
            remember(k)
            local shown=over[k.node] or raw[k.node]
            local x,y,z=shown[1],shown[2],shown[3]
            if j>1 and not reset then
                k[1]=x+(k[1]-k.requestX)/3
                k[2]=y+(k[2]-k.requestY)/3
                k[3]=z+(k[3]-k.requestZ)/3
                k.animation=j<#states and base and base[j]
                if not k.animation then edgeFrame(k,ch.j[j],targets[states[j-1].node],targets[k.node]) end
            else
                k[1],k[2],k[3]=x,y,z
            end
            k.requestX,k.requestY,k.requestZ=x,y,z
        end
        if not reset then
            fitChain(ch,states,2)
            resolveEdges(ch,states,p,false)
        end
    end
    if not reset then
        prepareLinks(p,targets,fixed)
        solveStrips(p,targets,over,false)
    else
        rememberDynamic(p,over)
    end
    return over
end

local function fitGroups(p,poses,over,reset,fixed)
    if p.garmentOrder then
        -- Links and strip rotations reference the guided rest shape, just as
        -- segment fitting does. Author chain indices remain stable.
        local targets=setmetatable({},{__index=poses})
        for _,states in ipairs(p.chains) do
            for node,row in pairs(states.garmentFrames) do targets[node]=row end
        end
        poses=targets
    end
    if p.def.links then
        prepareLinks(p,poses,fixed)
        if p.independentLinks==nil then p.independentLinks=independentLinks(p,over) end
        if p.independentLinks then
            if p.shortStrips==nil then p.shortStrips=not p.garmentOrder and compliantStrips(p.def) end
            if p.shortStrips and not reset then return solveStrips(p,poses,over,false) end
            solveIslands(p,poses,over,reset)
            if p.shortStrips then
                for _,states in ipairs(p.chains) do states.dynamicDirty=nil end
            end
            return
        end
    end
    if p.dynamicOnly then
        p.dynamicCycle=(p.dynamicCycle or 0)+1
        for _,k in ipairs(p.dynamicPoints) do
            k.groupX,k.groupY,k.groupZ=k[1],k[2],k[3]
        end
        for pass=1,16 do
            p.groupPass=pass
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
    for pass=1,16 do
        local residual=projectGroups(p,poses,over,pass==1 and not reset and sweptImpact)
        if residual<1e-6 then break end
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
            writeOverrides(ch,states,poses,over)
        end
        stripFrames(p,poses,over)
    end
    stripFrames(p,poses,over)
    rememberDynamic(p,over)
end
local function publishGarment(garment,ch,over)
    for n=ch.root_swing and 1 or 2,#ch.j do
        local node=ch.j[n][1][1]
        garment.publish(node,over[node])
    end
end
function M.step(obj,poses,reset,positionsOnly,historyOnly)
    if obj.direct then return directStep(obj,poses,reset) end
    local garment=obj.garment
    if garment then garment.begin(poses) end
    for _,p in ipairs(obj.profiles) do
        collider_points(p,garment and garment.colliderPose and garment.colliderPose(p) or poses)
        for ordinal=1,#p.order do
            local n=p.garmentOrder and p.garmentOrder[ordinal] or ordinal
            local ch,states=p.order[n],p.chains[n]
            local target=garment and garment.chain(states) or branchPose(ch,states,poses,obj.overrides)
            integrate(ch,states,target,obj.overrides,reset,garment)
            resolveEdges(ch,states,p,reset,false,not reset)
            -- Contact chains compute their orientation from the final displayed
            -- edge. Only their positions are needed in the fixed-step samples.
            if p.independentFrames and not reset then
                publishOffsetFrames(ch,states,poses,obj.overrides,2)
                states.dynamicWrite=true
            elseif not historyOnly or states.anchorOutput then
                writeOverrides(ch,states,poses,obj.overrides,positionsOnly and not reset and states.contact)
            end
            if garment then publishGarment(garment,ch,obj.overrides) end
        end
        if p.coupled then fitGroups(p,poses,obj.overrides,reset) end
    end
    return positionsOnly and not reset and obj.snapshots or obj.overrides
end
-- Display interpolation runs on its own clock. Sweep from the actual last
-- displayed pose, including frames without a fixed step, before writing bones.
function M.display(obj,poses,over,reset,sameSample,dt)
    if obj.direct then return directDisplay(obj,poses,over,reset,sameSample) end
    local garment=obj.garment
    if garment then garment.begin(poses,over) end
    for pi,p in ipairs(obj.profiles) do
        if reset then p.tailClock=nil
        elseif p.tails then p.tailClock=(p.tailClock or 0)+(dt or 1/60) end
        if garment and garment.colliderPose then collider_points(p,garment.colliderPose(p))
        else collider_points(p,poses,sameSample and sameSample.profiles[pi]) end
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
            if states.contact then
                local target
                if garment then
                    target=garment.chain(states)
                    for _,joint in ipairs(ch.j) do garment.joint(joint[1][1],true) end
                else target=branchPose(ch,states,poses,over) end
                local fixed=not garment and sameSample and sameSample.profiles[pi].chains[n]
                -- A recently pushed chain can have a large contact offset. Bias its
                -- display seed toward animation before applying all collision constraints.
                -- Fade over a sixth of a second after contact. Reduce the bias during a
                -- fast root swing, using quaternion chord length to estimate turn rate.
                local tailBias=0
                if p.tails and p.tailClock and states.lastTailContact and not reset then
                    local elapsed=dt or 1/60
                    local remaining=max(0,1-(p.tailClock-states.lastTailContact)*6)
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
                    resolveEdges(ch,states,p,false)
                    if p.independentFrames then
                        publishOffsetFrames(ch,states,poses,over,2)
                        states.dynamicWrite=true
                    else writeOverrides(ch,states,poses,over) end
                end
            end
            if garment then publishGarment(garment,ch,over) end
        end
        if p.dynamic and p.def.tailRecovery and not p.tailsChecked and not p.def.links then
            p.tails=tailSetup(p,p.def.tailRecovery)
            p.tailsChecked=true
        end
        if p.coupled and not reset then
            fitGroups(p,poses,over,false,sameSample and sameSample.profiles[pi])
            if p.tails then recoverTails(p,poses,over,dt or 1/60) end
        end
        if p.dynamic and reset then rememberDynamic(p,over) end
    end
    return over
end
return M

end)()
local function qmul(a,b)
    local x,y,z,w=unpack(a); local i,j,k,s=unpack(b)
    return {w*i+x*s+y*k-z*j,w*j-x*k+y*s+z*i,w*k+x*j-y*i+z*s,w*s-x*i-y*j-z*k}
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
local function angles(q)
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
    return {math.deg(a),math.deg(b),math.deg(c)}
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
local function readQ(u,n) return {E.Quaternion.to_elements(U.world_rotation(u,n))} end
local function driverAngles(s,input)
    local driver=s.drivers[input]
    if driver.frame~=s.frame then
        local q=s.rotations
        driver.angles=angles(qmul(inv(input[3]),qmul(inv(q[input[2]]),q[input[1]])))
        driver.frame=s.frame
    end
    return driver.angles
end
local function mappedRotation(r,first,second,interpolate)
    local ax,ay,az=0,0,0
    for i,axis in ipairs(r.axes) do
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
    if t>=1 then return {x,y,z,w} end
    local sign=w<0 and -1 or 1
    local a=math.acos(math.min(1,math.abs(w)))
    if a<1e-8 then return {0,0,0,1} end
    local scale=sign*math.sin(t*a)/math.sin(a)
    return {scale*x,scale*y,scale*z,math.cos(t*a)}
end

local function ruleRotation(s,r)
    return mappedRotation(r,driverAngles(s,r.inputs[1]),r.inputs[2] and driverAngles(s,r.inputs[2]),s.interpolate)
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

local function sample(s)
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
    for _,n in ipairs(s.def.sources) do
        local v=poses[n] or {}
        v[1],v[2],v[3]=E.Vector3.to_elements(U.world_position(s.u,n))
        v[4],v[5],v[6],v[7]=E.Quaternion.to_elements(U.world_rotation(s.u,n))
        local old=previous and previous[n]
        if old and v[1]==old[1] and v[2]==old[2] and v[3]==old[3] and
            v[4]==old[4] and v[5]==old[5] and v[6]==old[6] and v[7]==old[7] then
            v.version=old.version
        else
            v.version=s.frame
            stationary=false
        end
        if s.driverNodes[n] then s.rotations[n]={v[4],v[5],v[6],v[7]} end
        poses[n]=v
    end
    for _,node in ipairs(s.externalDrivers) do
        local q=readQ(s.u,node)
        local old=s.rotations[node]
        if not old or q[1]~=old[1] or q[2]~=old[2] or q[3]~=old[3] or q[4]~=old[4] then
            stationary=false
        end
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
                        q=qmul(q,ruleRotation(s,s.def.rules[b[5]]))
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
local function writePose(s,poses,over)
    local resolved=s.written
    for _,b in ipairs(s.def.localBones) do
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
            local frame=resolved[parent] or poses[parent]
            local x,y,z=driven[1]-frame[1],driven[2]-frame[2],driven[3]-frame[3]
            local i,j,k,w=-frame[4],-frame[5],-frame[6],frame[7]
            local ax,ay,az=2*(j*z-k*y),2*(k*x-i*z),2*(i*y-j*x)
            U.set_local_position(s.u,node,E.Vector3(x+w*ax+j*az-k*ay,y+w*ay+k*ax-i*az,z+w*az+i*ay-j*ax))
            local qx,qy,qz,qw=driven[4],driven[5],driven[6],driven[7]
            U.set_local_rotation(s.u,node,qengine(w*qx+i*qw+j*qz-k*qy,w*qy-i*qz+j*qw+k*qx,
                w*qz+i*qy-j*qx+k*qw,w*qw-i*qx-j*qy-k*qz))
            resolved[node]=driven
        else
            -- Animation-only descendants inherit their simulated parent's
            -- final transform, including helpers between two simulated bones.
            local pos,q=b[3],s.localRot[node] or b[4]
            U.set_local_position(s.u,node,E.Vector3(pos[1],pos[2],pos[3]))
            U.set_local_rotation(s.u,node,qengine(q[1],q[2],q[3],q[4]))
            if resolved[parent] then
                local world=s.inherited[node] or {}
                s.inherited[node]=world
                resolved[node]=compose(world,resolved[parent],pos,q)
            else resolved[node]=nil end
        end
    end
    W.update_unit(s.w,s.u)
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
local function anchorLocal(s,pose,over,out)
    out=out or {}
    for _,nodes in ipairs(s.anchors) do
        local a=displayAnchor(nodes,pose,over)
        local px,py,pz=a[1],a[2],a[3]
        local xx,xy,xz,yx,yy,yz,zx,zy,zz=anchorMatrix(a)
        for i=1,#nodes do
            local id=nodes[i]
            local v=over[id]
            local row=out[id]
            if not row then row={};out[id]=row end
            if s.positionSamples then
                transform(row,0,0,0,-a[4],-a[5],-a[6],a[7],v[1]-px,v[2]-py,v[3]-pz)
            elseif v[4] then localPose(row,a,v)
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
    for _,nodes in ipairs(s.anchors) do
        local a=displayAnchor(nodes,pose,out)
        local px,py,pz=a[1],a[2],a[3]
        local xx,xy,xz,yx,yy,yz,zx,zy,zz=anchorMatrix(a)
        for i=1,#nodes do
            local id=nodes[i]
            local v=current[id]
            local row=out[id]
            if not row then row={};out[id]=row end
            if s.positionSamples then
                local x,y,z=v[1],v[2],v[3]
                if prior then
                    local old=prior[id]
                    x,y,z=old[1]+lead*(x-old[1]),old[2]+lead*(y-old[2]),old[3]+lead*(z-old[3])
                end
                transform(row,px,py,pz,a[4],a[5],a[6],a[7],x,y,z)
            elseif v[4] then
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
    return out
end
local function newPoseState(w,u,id,def,step,route)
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
        anchors=anchorGroups(def.chains),localRot={},written={},inherited={},shown={},blendScratch={},
        samples={{},{},{},{},{}},warmSlot=#def.chains>0 and 1 or nil,
        drivers=drivers,driverNodes=driverNodes,externalDrivers=externalDrivers,rotations={},frame=0}
end

-- V2 only. Rules read world rotations from this solver tick. Physical targets
-- change the animated spring reference before length, angle and contact projection.
local function garmentProgram(s)
    local bones,rules={},{}
    for _,bone in ipairs(s.def.localBones) do bones[bone[1]]=bone end
    local solved,output,visiting={},{},{}
    local pairsByKey={}
    for _,r in ipairs(s.def.rules) do
        local cache={rule=r}
        rules[r.target]=cache
        for i,input in ipairs(r.inputs) do
            local key=string.format("%d/%d/%.17g/%.17g/%.17g/%.17g",input[1],input[2],unpack(input[3]))
            local pair=pairsByKey[key]
            if not pair then
                pair={src=input[1],ref=input[2],neutralInv=inv(input[3]),a={},b={}}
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
            pair.value=angles(qmul(pair.neutralInv,qmul(inv(b),a)))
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
            -- relative returns a new immutable angle tuple whenever its inputs change.
            if first~=cache.first or second~=cache.second then
                cache.rotation=mappedRotation(cache.rule,first,second,garmentCurve)
                cache.first,cache.second=first,second
            end
            q=qmul(q,cache.rotation)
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
    if Solver.canSampleStrips(s.def) then
        -- The display callback can share this result only on an identical
        -- fixed sample. Substep buffers are recycled, never cache by address.
        s.poseGroups={}
        for _,node in ipairs(s.def.sources) do
            s.poseGroups[#s.poseGroups+1]={node,bones={}}
        end
        function api.targets(inputs)
            raw=inputs
            for _,n in ipairs(s.def.sources) do output[n]=inputs[n] end
            for _,b in ipairs(s.def.localBones) do
                local n=b[1]
                output[n]=posed(n,output[b[2]],true,output[n])
            end
            return output
        end
        return api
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
            if p.display then
                for _,id in ipairs(s.def.tailRecovery or {}) do
                    local ch=s.def.chains[id];if ch then keep(ch.j[1][1][1]) end
                end
            end
            p.garmentMounts=list
        end
        function api.colliderPose(p)
            -- Keep a distinct sweep endpoint even when every row comes from raw.
            local view=setmetatable({},{__index=raw})
            for _,node in ipairs(p.garmentMounts) do view[node]={unpack(observed(node),1,7)} end
            return view
        end
    end
    function api.begin(inputs,shown)
        raw,pending=inputs,nil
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
    if s.garment and not s.garment.targets then pose=s.garment.finish(pose,over) end
    writePose(s,pose,over)
end
local function step(s,dt)
    local pose=sample(s)
    if #s.def.chains==0 then
        if s.garment then s.previous=pose end
        writeDisplay(s,pose,{})
        return
    end
    local prev=s.previous
    local fixed=s.def.fixed_dt or 1/60;local reset=not prev or dt>fixed*8+1e-7
    if not reset then
        for _,c in ipairs(s.def.chains) do
            local j=c.j[1][1][1];local a,b=prev[j],pose[j]
            if (a[1]-b[1])^2+(a[2]-b[2])^2+(a[3]-b[3])^2>9 then reset=true;break end
        end
    end
    if reset then
        if s.sim then Solver.reset(s.sim);Solver.reset(s.display)
        else
            s.sim=Solver.new({s.def},false,s.clockGuard,s.garment)
            Solver.prepareSnapshots(s.sim)
            s.display=Solver.new({s.def},true,s.clockGuard,s.garment)
            if s.garment and s.garment.bindMounts then
                s.garment.bindMounts(s.sim.profiles[1]);s.garment.bindMounts(s.display.profiles[1])
            end
            s.positionSamples=s.sim.direct or s.sim.profiles[1].independentFrames
        end
        s.acc=0;s.nearTick=math.abs(dt-fixed)<=fixed*.125
        local solved=Solver.step(s.sim,pose,true)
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
    writeDisplay(s,pose,Solver.display(s.display,pose,shown,reset,s.lastFixed==pose and s.sim,dt))
end
return function(w,u,id,def,route)
    -- Both clocks and all attached chains in a unit share the same decision.
    local clockGuard,legNodes={},{}
    for _,name in ipairs({"l_thigh","r_thigh","l_knee","r_knee","l_foot","r_foot"}) do
        if U.has_node(u,name) then legNodes[U.node(u,name)]=true end
    end
    for i,col in ipairs(def.cols) do
        clockGuard[i]=legNodes[col[1]] or legNodes[col[2]]
    end
    local state=newPoseState(w,u,id,def,step,route)
    state.clockGuard=clockGuard
    if route=="garment" then state.garment=garmentProgram(state) end
    return state
end
