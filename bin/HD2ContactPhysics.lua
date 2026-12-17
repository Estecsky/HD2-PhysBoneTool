-- HD2-Addon: mods/lc/ias_patch_physics
local function createAddon()
local E=rawget(_G,'stingray') or _G
local U,W=E.Unit,E.World
local Solver=(function()
-- Dance-stage secondary motion. Each actor owns its fixed-step state.
local M={}
local sqrt,max,min=math.sqrt,math.max,math.min
local function rotate(q,x,y,z)
    local i,j,k,w=q[4],q[5],q[6],q[7]
    local a,b,c=2*(j*z-k*y),2*(k*x-i*z),2*(i*y-j*x)
    return x+w*a+j*c-k*b,y+w*b+k*a-i*c,z+w*c+i*b-j*a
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
local function collider_points(profile,poses)
    local shared=profile.frameBodies
    for n,s in ipairs(profile.def.cols) do
        local c=profile.cols[n]
        local id=shared and profile.def.bodyIds[n]
        local src=shared and shared[id]
        if src then
            -- Bounds and particle radii belong to the reader, even when
            -- the same immutable animated shape serves several views.
            c[1],c[2],c[3]=src[1],src[2],src[3]
            c[4],c[5],c[6],c[7]=src[4],src[5],src[6],src[7]
        else
            c[1],c[2],c[3]=point(poses[s[1]],s[3],s[4],s[5])
            local bx,by,bz=point(poses[s[2]],s[6],s[7],s[8])
            c[4],c[5],c[6]=bx-c[1],by-c[2],bz-c[3]
            local length=c[4]^2+c[5]^2+c[6]^2
            c[7]=(s[10]==1 and length>1e-12) and 1/length or 0
            if s[10]==2 then
                c[4],c[5],c[6]=direction(rotate(poses[s[1]],s[6],s[7],s[8]))
            end
            if shared then shared[id]=c end
        end
        c[8]=s[9];c[9]=s[10];c.inside=s[11]
    end
end
-- Rigid rotation from the animated attachment to the parent chain's solved frame.
local function frameDelta(src,dst,q)
    q=q or {}
    local i,j,k,w=dst[4],dst[5],dst[6],dst[7]
    local a,b,c,d=-src[4],-src[5],-src[6],src[7]
    q[4],q[5],q[6],q[7]=w*a+i*d+j*c-k*b,w*b-i*c+j*d+k*a,w*c+i*b-j*a+k*d,w*d-i*a-j*b-k*c
    return q
end
local function movePose(p,src,dst,q,out)
    local x,y,z=rotate(q,p[1]-src[1],p[2]-src[2],p[3]-src[3])
    out=out or {}
    out[1],out[2],out[3]=dst[1]+x,dst[2]+y,dst[3]+z
    multiply(out,q[4],q[5],q[6],q[7],p)
    return out
end
function M.attachedPose(out,p,src,dst,scratch)
    return movePose(p,src,dst,frameDelta(src,dst,scratch),out)
end
local function project_contacts(x,y,z,j,cols,fx,fy,fz)
    for _,idx in ipairs(j[7]) do
        local c=cols[idx];local dx,dy,dz=x-c[1],y-c[2],z-c[3]
        if c[9]==2 then
            local push=j[6]+c[8]-(dx*c[4]+dy*c[5]+dz*c[6])
            if push>0 then x,y,z=x+push*c[4],y+push*c[5],z+push*c[6] end
        else
        local t=max(0,min(1,(dx*c[4]+dy*c[5]+dz*c[6])*c[7]))
        dx,dy,dz=dx-t*c[4],dy-t*c[5],dz-t*c[6]
        local d2=dx*dx+dy*dy+dz*dz;local radius=j[6]+c[8]
        if c.inside then radius=max(0,c[8]-j[6]) end
        if (c.inside and d2>radius*radius) or (not c.inside and d2<radius*radius) then
            local nx,ny,nz=direction(dx,dy,dz,fx,fy,fz)
            x,y,z=x-dx+nx*radius,y-dy+ny*radius,z-dz+nz*radius
        end
        end
    end
    return x,y,z
end
-- A hinge keeps its planar basis throughout a joint's contact visits.
local function hingeBasis(axis,dx,dy,dz)
    local x,y,z=axis[1],axis[2],axis[3]
    local n=sqrt(x*x+y*y+z*z)
    if n<=1e-7 then x,y,z=1,0,0
    else
        local inv=1/n
        x,y,z=x*inv,y*inv,z*inv
    end
    axis.x,axis.y,axis.z=x,y,z
    local dot=dx*x+dy*y+dz*z
    local a,b,c=dx-x*dot,dy-y*dot,dz-z*dot
    n=sqrt(a*a+b*b+c*c)
    if n<=1e-7 then
        if math.abs(x)<.8 then a,b,c=0,z,-y else a,b,c=-z,0,x end
        n=sqrt(a*a+b*b+c*c)
    end
    local inv=1/n
    a,b,c=a*inv,b*inv,c*inv
    axis.a,axis.b,axis.c=a,b,c
    axis.u,axis.v,axis.w=y*c-z*b,z*a-x*c,x*b-y*a
end

local function fitHinge(axis,dx,dy,dz,limit)
    local x,y,z=axis.x,axis.y,axis.z
    local a,b,c=axis.a,axis.b,axis.c
    local dot=dx*x+dy*y+dz*z
    local u,v,w=dx-x*dot,dy-y*dot,dz-z*dot
    local n=sqrt(u*u+v*v+w*w)
    if n<=1e-7 then return a,b,c end
    local inv=1/n
    u,v,w=u*inv,v*inv,w*inv
    local angle=math.atan2(x*(b*w-c*v)+y*(c*u-a*w)+z*(a*v-b*u),a*u+b*v+c*w)
    angle=max(-limit,min(angle,limit))
    local cosine,sine=math.cos(angle),math.sin(angle)
    return a*cosine+axis.u*sine,b*cosine+axis.v*sine,c*cosine+axis.w*sine
end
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
            local gradient=distance>1e-7 and scale({dx,dy,dz},1/distance) or orthogonal(unit({sx,sy,sz},{0,1,0}))
            local push=scale(gradient,penetration/(1+wa*wa+wb*wb))
            shift(particle.state,push,1);shift(ownerA,push,-wa);shift(ownerB,push,-wb)
            residual=max(residual,penetration)
        end
    end
    return residual
end
-- A twisted mount rotates under the first correction. Leave part of
-- that depth for the new normal, then estimate the remaining displacement
-- from the measured response instead of visiting the shape a third time.
local function projectBar(bar,frame,second,twisted)
    local c=bar.shape
    local ax,ay,az=point(frame,c[3],c[4],c[5])
    local x,y,z=0,0,0
    if c[10]==1 then
        x,y,z=point(frame,c[6],c[7],c[8])
        x,y,z=x-ax,y-ay,z-az
    end
    local length=x*x+y*y+z*z
    local owner=bar.state
    local residual=0
    for i=1,#bar do
        local hit=bar[i]
        local k=hit.state
        local dx,dy,dz=k[1]-ax,k[2]-ay,k[3]-az
        local t=length>1e-14 and clamp((dx*x+dy*y+dz*z)/length,0,1) or 0
        dx,dy,dz=dx-t*x,dy-t*y,dz-t*z
        local d2=dx*dx+dy*dy+dz*dz
        local radius=hit.radius
        if not second then hit.depth=nil end
        if d2<radius*radius and k~=owner then
            local distance=sqrt(d2)
            local depth=radius-distance
            if depth>=1e-6 then
                if distance>1e-7 then
                    local inv=1/distance
                    dx,dy,dz=dx*inv,dy*inv,dz*inv
                else
                    local normal=orthogonal(unit({x,y,z},{0,1,0}))
                    dx,dy,dz=normal[1],normal[2],normal[3]
                end
                if second and hit.depth then
                    local ratio=depth*(dx*hit.x+dy*hit.y+dz*hit.z)/hit.depth
                    -- Extrapolate only a shrinking normal error. Cap the
                    -- correction at four times the measured displacement.
                    if ratio>0 and ratio<1 then
                        depth=depth*(twisted and .75 or 1)/(1-min(ratio,.75))
                    end
                else
                    hit.depth,hit.x,hit.y,hit.z=depth,dx,dy,dz
                end
                if twisted then
                    if second then depth=depth+min(.0005,.05*depth)
                    else depth=depth*.75 end
                end
                local step=depth*.5
                dx,dy,dz=dx*step,dy*step,dz*step
                k[1],k[2],k[3]=k[1]+dx,k[2]+dy,k[3]+dz
                owner[1],owner[2],owner[3]=owner[1]-dx,owner[2]-dy,owner[3]-dz
                bar.owner.dirty,hit.chain.dirty=true,true
                residual=max(residual,depth)
            end
        end
    end
    return residual
end

local function projectGroups(p,poses)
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
    return residual
end
local function constrain(x,y,z,px,py,pz,dx,dy,dz,length,j,axis)
    local a,b,c=direction(x-px,y-py,z-pz,dx,dy,dz)
    if axis then
        if axis.hinge then
            a,b,c=fitHinge(axis,a,b,c,j[12])
            return px+a*length,py+b*length,pz+c*length
        end
        local v=orientedLimit({dx,dy,dz},{a,b,c},axis,j)
        return px+v[1]*length,py+v[2]*length,pz+v[3]*length
    end
    local dot=max(-1,min(1,dx*a+dy*b+dz*c))
    if dot<j[4] then
        local tx,ty,tz=direction(a-dx*dot,b-dy*dot,c-dz*dot,0,0,0)
        if tx==0 and ty==0 and tz==0 then a,b,c=dx,dy,dz
        else a,b,c=dx*j[4]+tx*j[5],dy*j[4]+ty*j[5],dz*j[4]+tz*j[5] end
    end
    return px+a*length,py+b*length,pz+c*length
end
function M.new(definitions)
    local obj={profiles={},overrides={}}
    for _,def in ipairs(definitions) do
        local p={def=def,cols={},chains={},nodes={}};obj.profiles[#obj.profiles+1]=p
        -- Only a forest with external roots and no feedback can omit
        -- publishing substeps older than the two presentation samples.
        p.skipHistory=#definitions==1 and not (def.links or def.dynamic or def.nested)
        p.stripFeedback=def.dynamic
        for i=1,#def.cols do p.cols[i]={} end
        for i,ch in ipairs(def.chains) do
            if ch.attach then p.stripFeedback=true;p.skipHistory=false end
            local states={basis={}};p.chains[i]=states
            for n,j in ipairs(ch.j) do
                states[n]={}
                if n>1 or ch.root_swing then p.nodes[j[1][1]]={state=states[n],radius=j[6]} end
                if n>1 or ch.root_swing then for _,id in ipairs(j[1]) do obj.overrides[id]={} end end
            end
        end
        if p.skipHistory then
            for _,ch in ipairs(def.chains) do
                if obj.overrides[ch.j[1][1][1]] then p.skipHistory=false;break end
            end
        end
    end
    return obj
end
local function publishChain(ch,states,poses,overrides)
    for n=ch.root_swing and 1 or 2,#states do
        local j,k=ch.j[n],states[n]
        local target=poses[j[1][1]]
        local i,b,c,w=0,0,0,1
        local neighbor=n<#states and n+1 or (ch.root_swing and n-1)
        if neighbor then
            -- For a swung leaf both vectors point back to its parent. Their
            -- shortest rotation is the rotation of the incoming segment.
            local child=poses[ch.j[neighbor][1][1]];local next_state=states[neighbor]
            local ax,ay,az=direction(child[1]-target[1],child[2]-target[2],child[3]-target[3],0,0,1)
            local bx,by,bz=direction(next_state[1]-k[1],next_state[2]-k[2],next_state[3]-k[3],ax,ay,az)
            i,b,c,w=swing(ax,ay,az,bx,by,bz)
        end
        for _,id in ipairs(j[1]) do
            local out=overrides[id];local src=poses[id]
            out[1],out[2],out[3]=src[1]+k[1]-target[1],src[2]+k[2]-target[2],src[3]+k[3]-target[3]
            multiply(out,i,b,c,w,src)
        end
    end
end
local function integrate(ch,states,cols,poses,overrides,reset,project,defer)
    if ch.attach then
        local src,dst=poses[ch.attach],overrides[ch.attach]
        local delta=frameDelta(src,dst)
        local branch={}
        for _,j in ipairs(ch.j) do
            for _,id in ipairs(j[1]) do branch[id]=movePose(poses[id],src,dst,delta) end
        end
        poses=branch
    end
    if not project then
        for _,state in ipairs(states) do state[11],state[12],state[13]=state[1],state[2],state[3] end
    end
    local prev_target,previous
    local basis=states.basis
    basis[4],basis[5],basis[6],basis[7]=0,0,0,1
    for n,j in ipairs(ch.j) do
        local k=states[n];local target=poses[j[1][1]]
        local x,y,z=target[1],target[2],target[3]
        if n==1 or reset then
            local root=n==1 and not ch.root_swing and overrides[j[1][1]]
            if root and root[1] and not reset then x,y,z=root[1],root[2],root[3] end
            k[1],k[2],k[3],k[4],k[5],k[6]=x,y,z,x,y,z
        else
            local ax,ay,az=x-prev_target[1],y-prev_target[2],z-prev_target[3]
            local length=sqrt(ax*ax+ay*ay+az*az)
            local ux,uy,uz=direction(ax,ay,az,0,0,1)
            local dx,dy,dz=rotate(basis,ux,uy,uz)
            local px,py,pz=previous[1],previous[2],previous[3]
            -- A reset can immediately project an attached chain. Its first
            -- predicted sample has no prior bend frame to read.
            local cx,cy,cz
            if project then
                cx,cy,cz=k[1],k[2],k[3]
            else
                local damping,force=j[3],ch.force
                cx=k[1]+(k[1]-k[4])*(1-damping)+(x-k[7])*damping+force[1]
                cy=k[2]+(k[2]-k[5])*(1-damping)+(y-k[8])*damping+force[2]
                cz=k[3]+(k[3]-k[6])*(1-damping)+(z-k[9])*damping+force[3]
                local gx,gy,gz=x,y,z
                if ch.bend then
                    gx=previous[11]+states[1][1]-states[1][11]+dx*length
                    gy=previous[12]+states[1][2]-states[1][12]+dy*length
                    gz=previous[13]+states[1][3]-states[1][13]+dz*length
                end
                cx,cy,cz=cx+(gx-cx)*j[2],cy+(gy-cy)*j[2],cz+(gz-cz)*j[2]
            end
            if j[8] then
                local rx,ry,rz=rotate(prev_target,j[8],j[9],j[10])
                dx,dy,dz=rotate(basis,rx,ry,rz)
                dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
            end
            local axis
            if j[11] then
                local ax,ay,az=rotate(prev_target,j[14],j[15],j[16])
                axis={rotate(basis,ax,ay,az)}
            end
            cx,cy,cz=constrain(cx,cy,cz,px,py,pz,dx,dy,dz,length,j,axis)
            if #j[7]>0 then
                for iteration=1,8 do
                    local xx,yy,zz=project_contacts(cx,cy,cz,j,cols,dx,dy,dz)
                    if math.abs(xx-cx)+math.abs(yy-cy)+math.abs(zz-cz)<1e-6 then break end
                    local ax,ay,az=constrain(xx,yy,zz,px,py,pz,dx,dy,dz,length,j,axis)
                    if ax==cx and ay==cy and az==cz then break end
                    cx,cy,cz=ax,ay,az
                end
            end
            if not project then k[4],k[5],k[6]=k[1],k[2],k[3] end
            k[1],k[2],k[3]=cx,cy,cz
            if ch.bend and n<#states then
                local sx,sy,sz=direction(cx-px,cy-py,cz-pz,ux,uy,uz)
                basis[4],basis[5],basis[6],basis[7]=swing(ux,uy,uz,sx,sy,sz)
            end
        end
        k[7],k[8],k[9]=target[1],target[2],target[3]
        prev_target,previous=target,k
    end
    if not defer then publishChain(ch,states,poses,overrides) end
end
local function sameInputs(ch,poses,cols,entry)
    if #ch.shareInputs~=#entry.inputs then return false end
    for i,node in ipairs(ch.shareInputs) do
        local a,b=poses[node],entry.poses[entry.inputs[i]]
        for k=1,7 do if a[k]~=b[k] then return false end end
    end
    -- Compare the geometry actually passed to contact projection. Bone frames
    -- can differ in their unused axes even when the sphere or capsule agrees.
    local contacts=ch.shareColliders
    if #contacts~=#entry.colIds then return false end
    for i,id in ipairs(contacts) do
        local a,b=cols[id],entry.cols[entry.colIds[i]]
        for k=1,6 do
            if a[k]~=b[k] and not (math.abs(a[k]-b[k])<=1e-8) then return false end
        end
        if (a[7]==0)~=(b[7]==0) or not (math.abs(a[7]-b[7])<=1e-8*max(a[7],b[7])) then return false end
    end
    return true
end
local function copyValues(dst,src,count)
    for k=1,count do dst[k]=src[k] end
    return dst
end
-- A hit copies Verlet history as well as the pose, so a consumer can split
-- from this group on the very next tick without snapping to its rest pose.
local function sharedIntegrate(p,n,poses,over,reset,bucket,intermediate)
    local ch=p.def.chains[n]
    local before=p.history and p.history[n]
    local entry=bucket[ch.shareKey]
    while entry do
        if (reset or (before and entry.before==before)) and sameInputs(ch,poses,p.cols,entry) then
            for i,j in ipairs(ch.j) do
                copyValues(p.chains[n][i],entry.states[i],9)
                if i>1 or ch.root_swing then copyValues(over[j[1][1]],entry.outputs[i],7) end
            end
            p.history=p.history or {};p.history[n]=entry.token
            return
        end
        entry=entry.next
    end
    integrate(ch,p.chains[n],p.cols,poses,over,reset)
    local token={}
    p.history=p.history or {};p.history[n]=token
    local states=intermediate and {} or p.chains[n]
    local outputs={}
    for i,j in ipairs(ch.j) do
        if intermediate then states[i]=copyValues({},p.chains[n][i],9) end
        if i>1 or ch.root_swing then
            local q=over[j[1][1]]
            outputs[i]=intermediate and copyValues({},q,7) or q
        end
    end
    local cols=p.cols
    if intermediate then
        cols={};for _,id in ipairs(ch.shareColliders) do cols[id]=copyValues({},p.cols[id],7) end
        -- The producer can overwrite the interpolation rows before another
        -- armor piece consumes this fixed tick's shared state.
        local saved={}
        for _,id in ipairs(ch.shareInputs) do saved[id]=copyValues({},poses[id],7) end
        poses=saved
    end
    bucket[ch.shareKey]={before=before,token=token,poses=poses,inputs=ch.shareInputs,cols=cols,colIds=ch.shareColliders,
        states=states,outputs=outputs,next=bucket[ch.shareKey]}
end
local REFIT_RADIUS=.02

-- Compile a schedule per instance. A swinging root is an output, not an
-- input from another chain. Only readers of a solved transform need that
-- transform published between visits. All other rotations can wait.
local function bindRefits(p,over)
    local def=p.def
    local groups={localSpace=not (def.nested or p.stripFeedback),active={}}
    -- Every linked profile gets the same budget, including reset and catch-up ticks.
    groups.passes=2
    local owners={}
    for i,ch in ipairs(def.chains) do
        local states=p.chains[i]
        local rows={{0,0,0,0,0,0,1},chain=ch,states=states,rotation={}}
        groups[i]=rows
        for n=ch.root_swing and 1 or 2,#states do
            for _,id in ipairs(ch.j[n][1]) do
                if owners[id] then
                    owners[id].publish,rows.publish=true,true
                    groups.localSpace=false
                end
                owners[id]=rows
            end
        end
        if ch.root_swing then groups.localSpace=false end
        for n=2,#states do
            local j=ch.j[n]
            local edge={0,0,0,joint=j,k=states[n],contacts={},near={},free=j[4]<=-1 and not j[11]}
            if #j[7]==0 then edge.noContacts=true end
            rows[n]=edge
            if j[11] then
                edge.axis={hinge=j[11]=="HINGE"}
                groups.localSpace=false
            end
            for slot,index in ipairs(j[7]) do
                local c=p.cols[index]
                local r=j[6]+c[8]
                if c.inside or r<0 then
                    edge.fullContacts=true
                    groups.localSpace=false
                end
                edge.contacts[slot]={c,r,r*r,(r+REFIT_RADIUS+1e-6)^2}
            end
        end
    end
    for _,rows in ipairs(groups) do
        local ch=rows.chain
        local root=ch.j[1][1][1]
        local parent=not ch.root_swing and over[root]
        if parent or ch.attach then
            groups.localSpace=false
            if parent and owners[root] then owners[root].publish=true end
            if ch.attach and owners[ch.attach] then owners[ch.attach].publish=true end
            rows.parent=parent
            rows.source=owners[ch.attach] or (parent and owners[root])
            rows.linked=true
            -- A moving attachment changes every target in this branch.
            if ch.attach then rows.publish=true end
        end
    end
    for _,link in ipairs(def.links or {}) do
        local a,b=groups[link[1]],groups[link[2]]
        a.linked,b.linked=true,true
        if link[5] and #a~=#b then groups.localSpace=false end
        for _,cap in ipairs(link[6]) do
            groups.capsules=true
            groups.localSpace=false
            if cap[1]==1 then a.restoreRoot,b.restoreRoot=true,true end
            for _,id in ipairs(cap[3]) do owners[id].linked=true end
        end
    end
    for index,entry in ipairs(def.dynamic or {}) do
        local shape=def.cols[entry[1]]
        local owner=owners[shape[1]]
        owner.linked,owner.publish=true,true
        local bar={shape=shape,owner=owner,state=p.nodes[shape[1]].state}
        for _,id in ipairs(entry[2]) do
            local node=p.nodes[id]
            owners[id].linked=true
            local radius=shape[9]+node.radius
            bar[#bar+1]={state=node.state,chain=owners[id],radius=radius}
        end
        groups.bars=groups.bars or {}
        groups.bars[index]=bar
    end
    return groups
end

-- Rest lengths, reference vectors and collision geometry change only at
-- the next animation sample. Each row keeps the last completed position.
local function beginRefits(groups,poses)
    local active=groups.active
    for i=1,#groups do
        local rows=groups[i]
        active[i]=rows
        local prev=poses[rows.chain.j[1][1][1]]
        local root=rows[1]
        root[1],root[2],root[3]=prev[1],prev[2],prev[3]
        rows.first=2
        for n=2,#rows do
            local edge=rows[n]
            local j=edge.joint
            local target=poses[j[1][1]]
            local x,y,z=target[1]-prev[1],target[2]-prev[2],target[3]-prev[3]
            edge.length=sqrt(x*x+y*y+z*z)
            edge.ux,edge.uy,edge.uz=direction(x,y,z,0,0,1)
            if j[8] then edge.rx,edge.ry,edge.rz=rotate(prev,j[8],j[9],j[10]) end
            if edge.axis then edge.ax,edge.ay,edge.az=rotate(prev,j[14],j[15],j[16]) end
            local k=edge.k
            edge[1],edge[2],edge[3]=k[1],k[2],k[3]
            edge.inputX=nil
            edge.dx=nil
            edge.count=nil
            prev=target
        end
    end
end

-- All collider endpoints are stationary within a single fixed tick.
-- Retain every candidate in a 2 cm sphere and recheck the full ordered
-- contact list if any intermediate correction leaves it.
local function nearPoint(edge,x,y,z)
    local dx,dy,dz=x-edge.clearX,y-edge.clearY,z-edge.clearZ
    return dx*dx+dy*dy+dz*dz<REFIT_RADIUS*REFIT_RADIUS
end

local function selectContacts(edge,x,y,z)
    local batched=edge.contacts
    local count=0
    local near=edge.near
    for i=1,#batched do
        local row=batched[i]
        local c=row[1]
        local dx,dy,dz=x-c[1],y-c[2],z-c[3]
        local dot=dx*c[4]+dy*c[5]+dz*c[6]
        local candidate
        if c[9]==2 then
            -- The forbidden half-space extends indefinitely behind the plane.
            candidate=dot<row[2]+REFIT_RADIUS+1e-6
        else
            local t=dot*c[7]
            if t<0 then t=0 elseif t>1 then t=1 end
            dx,dy,dz=dx-t*c[4],dy-t*c[5],dz-t*c[6]
            candidate=dx*dx+dy*dy+dz*dz<row[4]
        end
        if candidate then
            count=count+1
            near[count]=row
        end
    end
    edge.clearX,edge.clearY,edge.clearZ=x,y,z
    edge.count=count
end

local function pointContacts(edge,x,y,z,fx,fy,fz)
    if not edge.count or edge.count==0 or not nearPoint(edge,x,y,z) then selectContacts(edge,x,y,z) end
    local near=edge.near
    for i=1,edge.count do
        local row=near[i]
        local c=row[1]
        local dx,dy,dz=x-c[1],y-c[2],z-c[3]
        local dot=dx*c[4]+dy*c[5]+dz*c[6]
        if c[9]==2 then
            local push=row[2]-dot
            if push>0 then
                x,y,z=x+push*c[4],y+push*c[5],z+push*c[6]
                if not nearPoint(edge,x,y,z) then return nil end
            end
        else
            local t=dot*c[7]
            if t<0 then t=0 elseif t>1 then t=1 end
            dx,dy,dz=dx-t*c[4],dy-t*c[5],dz-t*c[6]
            local d2=dx*dx+dy*dy+dz*dz
            if d2<row[3] then
                if not fx and d2<1e-14 then return nil end
                local nx,ny,nz=direction(dx,dy,dz,fx,fy,fz)
                local r=row[2]
                x,y,z=x-dx+nx*r,y-dy+ny*r,z-dz+nz*r
                if not nearPoint(edge,x,y,z) then return nil end
            end
        end
    end
    return x,y,z
end

-- Recreate the incoming bend only at a limited joint or singular fallback.
local function refitAxis(rows,n)
    local previous,edge=rows[n-1],rows[n]
    local j=edge.joint
    local px,py,pz=previous[1],previous[2],previous[3]
    local dx,dy,dz
    local ux,uy,uz=edge.ux,edge.uy,edge.uz
    local i,b,c,w=0,0,0,1
    if n>2 and rows.chain.bend then
        local a=rows[n-2]
        local ax,ay,az=previous.ux,previous.uy,previous.uz
        local sx,sy,sz=direction(px-a[1],py-a[2],pz-a[3],ax,ay,az)
        i,b,c,w=swing(ax,ay,az,sx,sy,sz)
    end
    local x,y,z=edge.rx or ux,edge.ry or uy,edge.rz or uz
    local tx,ty,tz=2*(b*z-c*y),2*(c*x-i*z),2*(i*y-b*x)
    dx,dy,dz=x+w*tx+b*tz-c*ty,y+w*ty+c*tx-i*tz,z+w*tz+i*ty-b*tx
    if j[8] then dx,dy,dz=direction(dx,dy,dz,ux,uy,uz) end
    if edge.axis then
        local q=rows.rotation
        q[4],q[5],q[6],q[7]=i,b,c,w
        edge.axis[1],edge.axis[2],edge.axis[3]=rotate(q,edge.ax,edge.ay,edge.az)
        if edge.axis.hinge then hingeBasis(edge.axis,dx,dy,dz) end
    end
    if n==2 or not rows.chain.bend or (not rows.linked and n==rows.first) then
        edge.dx,edge.dy,edge.dz=dx,dy,dz
    end
    return dx,dy,dz
end

local function refitChain(rows,cols)
    local first=rows.first
    local previous=rows[first-1]
    local prefix=true
    for n=first,#rows do
        local edge=rows[n]
        local k=edge.k
        local x,y,z=k[1],k[2],k[3]
        if prefix and x==edge.inputX and y==edge.inputY and z==edge.inputZ then
            k[1],k[2],k[3]=edge[1],edge[2],edge[3]
        else
            prefix=false
            edge.inputX,edge.inputY,edge.inputZ=x,y,z
            local px,py,pz=previous[1],previous[2],previous[3]
            local length=edge.length
            local dx,dy,dz
            if edge.dx then dx,dy,dz=edge.dx,edge.dy,edge.dz
            elseif not edge.free then dx,dy,dz=refitAxis(rows,n) end
            local cx,cy,cz
            local ax,ay,az=x-px,y-py,z-pz
            -- The initial fit plus eight contact revisits share the exact
            -- multiplication order of constrain(). A full cone consumes
            -- no desired axis except for coincident points.
            for iteration=0,8 do
                local d=ax*ax+ay*ay+az*az
                if d<1e-14 then
                    if not dx then dx,dy,dz=refitAxis(rows,n) end
                    ax,ay,az=dx,dy,dz
                else
                    local inv=1/sqrt(d)
                    ax,ay,az=ax*inv,ay*inv,az*inv
                end
                if edge.axis and edge.axis.hinge then
                    ax,ay,az=fitHinge(edge.axis,ax,ay,az,edge.joint[12])
                elseif edge.axis then
                    local v=orientedLimit({dx,dy,dz},{ax,ay,az},edge.axis,edge.joint)
                    ax,ay,az=v[1],v[2],v[3]
                elseif not edge.free then
                    local cosine=edge.joint[4]
                    local dot=dx*ax+dy*ay+dz*az
                    if dot< -1 then dot=-1 elseif dot>1 then dot=1 end
                    if dot<cosine then
                        local tx,ty,tz=ax-dx*dot,ay-dy*dot,az-dz*dot
                        local t=tx*tx+ty*ty+tz*tz
                        if t<1e-14 then
                            ax,ay,az=dx,dy,dz
                        else
                            local inv=1/sqrt(t)
                            local sine=edge.joint[5]
                            ax,ay,az=dx*cosine+tx*inv*sine,dy*cosine+ty*inv*sine,dz*cosine+tz*inv*sine
                        end
                    end
                end
                local xx,yy,zz=px+ax*length,py+ay*length,pz+az*length
                if xx==cx and yy==cy and zz==cz then break end
                cx,cy,cz=xx,yy,zz
                if iteration==8 or edge.noContacts then break end
                if edge.count==0 then
                    local rx,ry,rz=cx-edge.clearX,cy-edge.clearY,cz-edge.clearZ
                    if rx*rx+ry*ry+rz*rz<REFIT_RADIUS*REFIT_RADIUS then break end
                end
                if edge.fullContacts then xx=nil
                else xx,yy,zz=pointContacts(edge,cx,cy,cz,dx,dy,dz) end
                if not xx then
                    if not dx then dx,dy,dz=refitAxis(rows,n) end
                    xx,yy,zz=project_contacts(cx,cy,cz,edge.joint,cols,dx,dy,dz)
                end
                if math.abs(xx-cx)+math.abs(yy-cy)+math.abs(zz-cz)<1e-6 then break end
                ax,ay,az=xx-px,yy-py,zz-pz
            end
            edge[1],edge[2],edge[3]=cx,cy,cz
            k[1],k[2],k[3]=cx,cy,cz
            -- Only an unlinked chain can permanently retire a prefix within
            -- this tick. Its parent and its own input are now both fixed.
            if n==rows.first and not rows.linked and x==cx and y==cy and z==cz then
                rows.first=n+1
            end
        end
        previous=edge
    end
end

local function refitRows(rows,p,poses,over)
    if rows.chain.attach then
        integrate(rows.chain,rows.states,p.cols,poses,over,false,true)
    elseif rows.first<=#rows then
        if rows.parent or rows.restoreRoot then
            local root,k=rows[1],rows.states[1]
            local src=rows.parent and over[rows.chain.j[1][1][1]]
            if src and src[1] then
                root[1],root[2],root[3]=src[1],src[2],src[3]
                rows[2].inputX=nil
            end
            k[1],k[2],k[3]=root[1],root[2],root[3]
            k[4],k[5],k[6]=k[1],k[2],k[3]
        end
        refitChain(rows,p.cols)
        if rows.publish then publishChain(rows.chain,rows,poses,over) end
    end
end

-- Link corrections and strip twist change the capsule frame. Use both
-- visits on the fitted mount. Refit only the strands displaced by a hit
-- and the branches that consume them, in the original hierarchy order.
local function fitBars(p,poses,over,refit)
    local groups=p.refits
    local twisted=p.stripRows and #p.stripRows>0
    for pass=1,groups.passes do
        if groups.mounts then stripFrames(p,poses,over,false,groups.mounts) end
        local peak=0
        for _,bar in ipairs(groups.bars) do
            peak=max(peak,projectBar(bar,over[bar.shape[1]],pass==2,twisted))
        end
        if peak==0 then return groups.remaining end
        for _,rows in ipairs(groups) do
            if rows.dirty or (rows.source and rows.source.dirty) then
                rows.dirty=true
                refit(rows,p,poses,over)
            end
        end
        for _,rows in ipairs(groups) do rows.dirty=nil end
    end
end

local function refitLinks(p,poses,over)
    local groups=p.refits
    beginRefits(groups,poses)
    local active,count=groups.active,#groups
    for pass=1,groups.passes do
        local residual=0
        if groups.capsules then
            residual=projectGroups(p,poses)
        else
            for i=1,#p.links do
                local correction=linkProjection(p.links[i],poses)
                if correction>residual then residual=correction end
            end
        end
        if residual<1e-6 then break end
        local remaining=0
        for i=1,count do
            local rows=active[i]
            refitRows(rows,p,poses,over)
            -- Retire only chains whose contacts have reached an exact fixed
            -- point and which no remaining constraint can write.
            if rows.first<=#rows then
                remaining=remaining+1
                active[remaining]=rows
            end
        end
        count=remaining
        if (p.nested or p.stripFeedback and not groups.bars) and pass<groups.passes then
            stripFrames(p,poses,over)
        end
    end
    local remaining
    if groups.bars then remaining=fitBars(p,poses,over,refitRows) end
    -- The last sub-threshold projection belongs to particle history and
    -- strip twist. Only completed fits contribute to the displayed swing.
    for i=1,#groups do
        local rows=groups[i]
        if not rows.publish then publishChain(rows.chain,rows,poses,over) end
    end
    if not remaining or #remaining>0 then stripFrames(p,poses,over,false,remaining) end
end

function M.sweptBar(row,shape)
    return row[3] or shape[1]~=shape[2] or shape[10]==2 or shape[11]
end

-- A group with one rigid animation root
-- can simulate in that frame. Never share mutable rows with a second actor.
local LOCAL_PASSES=2
local PLANE_PASSES=2
local function localStripPlan(p)
    local def=p.def
    if not p.refits.localSpace or not p.stripRows or #def.rules>0 then return end
    local root=def.chains[1].j[1][1][1]
    local rest={[root]={0,0,0,0,0,0,1}}
    local parents={}
    for _,bone in ipairs(def.localBones) do
        local parent=rest[bone[2]]
        if not parent or bone[5] or bone[7] or rest[bone[1]] then return end
        local q=bone[4]
        local r={point(parent,unpack(bone[3]))}
        local tmp={0,0,0,q[1],q[2],q[3],q[4]}
        multiply(r,parent[4],parent[5],parent[6],parent[7],tmp)
        rest[bone[1]]=r
        parents[bone[1]]=bone[2]
    end
    for _,c in ipairs(def.cols) do
        if parents[c[1]] or parents[c[2]] then return end
    end
    local plan={root=root,rest=rest,linked={},rigid={},inv={},old={},older={},a={},b={}}
    local seen={}
    local count=0
    for i,ch in ipairs(def.chains) do
        if ch.j[1][1][1]~=root then return end
        local states=p.chains[i]
        local rows=p.refits[i]
        local prev=rest[root]
        for n=2,#states do
            local j=ch.j[n]
            local id=j[1][1]
            if #j[1]~=1 or seen[id] or parents[id]~=ch.j[n-1][1][1] then return end
            seen[id]=true
            local v,k=rest[id],states[n]
            local x,y,z=v[1]-prev[1],v[2]-prev[2],v[3]-prev[3]
            k.len=sqrt(x*x+y*y+z*z)
            k.ux,k.uy,k.uz=direction(x,y,z,0,0,1)
            if j[8] then k.rx,k.ry,k.rz=rotate(prev,j[8],j[9],j[10]) end
            k.rest,k.node,k.joint,k.contacts=v,id,j,rows[n].contacts
            if rows.linked then
                for _,row in ipairs(k.contacts) do
                    if row[1][9]==2 then states.planeLinked=true end
                end
            end
            prev=v
            count=count+1
        end
        states.chain=ch
        states.linked=rows.linked
        if rows.linked then plan.linked[#plan.linked+1]=states end
    end
    if count~=#def.localBones then return end
    prepareLinks(p,rest)
    -- Share one transform of the body geometry across a rigid forest.
    -- Each component selects its own gain and second traversal order.
    plan.second={}
    for _,g in ipairs(p.indices and {p} or linkComponents(p)) do
        local authored,plane=false,false
        for _,row in ipairs(g.links) do
            local link=row.source
            if not link[5] or link[3]<=1e-5 or link[3]>.25 or link[4]<=1e-6 or #row.a<=3 then
                authored=true
            end
            if row.a.planeLinked or row.b.planeLinked then plane=true end
        end
        for i,row in ipairs(g.links) do
            row.authored=authored
            row.a.planeLinked,row.b.planeLinked=plane or authored,plane or authored
            plan.second[#plan.second+1]=authored and row or g.links[#g.links+1-i]
            if authored then plan.authored=true end
        end
    end
    plan.passes=LOCAL_PASSES
    for _,row in ipairs(p.links) do
        if row.edges then row.a.localStrip,row.b.localStrip=true,true end
        if row.authored then
            row.passes=LOCAL_PASSES
            row.combined=row.strength
        elseif row.a.planeLinked then
            plan.passes=PLANE_PASSES
            row.passes=PLANE_PASSES
            -- Two sweeps combine the full relative correction. With four
            -- sweeps use the half-displacement of each moving endpoint.
            if PLANE_PASSES==2 then
                row.combined=1-(1-row.strength)^(16/PLANE_PASSES)
            else
                row.combined=min(.62,2*(1-(1-row.strength/2)^(16/PLANE_PASSES)))
            end
        else
            row.passes=LOCAL_PASSES
            row.combined=min(.62,2*(1-(1-row.strength/2)^(16/LOCAL_PASSES)))
        end
    end
    for _,row in ipairs(p.stripRows) do
        row.tx,row.ty,row.tz,row.wx,row.wy,row.wz=stripAxes(rest[row[5]],rest[row[6]],rest[row[7]],rest[row[8]],0,1,0)
    end
    return plan
end

local function localFrame(out,inv,base,prior)
    out[1],out[2],out[3]=rotate(inv,prior[1]-base[1],prior[2]-base[2],prior[3]-base[3])
    multiply(out,inv[4],inv[5],inv[6],inv[7],prior)
end

-- The hot path has already excluded oriented limits and keeps the original
-- cone length, sign and coincident-axis conventions.
local function fitCone(x,y,z,px,py,pz,dx,dy,dz,length,j)
    local ax,ay,az=x-px,y-py,z-pz
    local distance=ax*ax+ay*ay+az*az
    if distance<1e-14 then
        ax,ay,az=dx,dy,dz
    else
        local inv=1/sqrt(distance)
        ax,ay,az=ax*inv,ay*inv,az*inv
    end
    local cosine=j[4]
    if cosine<=-1 then return px+ax*length,py+ay*length,pz+az*length end
    local dot=dx*ax+dy*ay+dz*az
    if dot<cosine or cosine>1 then
        if dot< -1 then dot=-1 elseif dot>1 then dot=1 end
        local tx,ty,tz=ax-dx*dot,ay-dy*dot,az-dz*dot
        local d=tx*tx+ty*ty+tz*tz
        if d<1e-14 then
            ax,ay,az=dx,dy,dz
        else
            local inv=1/sqrt(d)
            local sine=j[5]
            ax,ay,az=dx*cosine+tx*inv*sine,dy*cosine+ty*inv*sine,dz*cosine+tz*inv*sine
        end
    end
    return px+ax*length,py+ay*length,pz+az*length
end

-- Keep the finite bounds adjacent to the primitive in the hot point loop.
-- Planes and enclosing volumes always participate, in authored order.
local function pointBounds(c,r)
    if c[9]==2 or c.inside then
        c[10],c[11],c[12]=-math.huge,-math.huge,-math.huge
        c[13],c[14],c[15]=math.huge,math.huge,math.huge
    else
        local x,y,z=c[1],c[2],c[3]
        local u,v,w=0,0,0
        if c[7]>0 then u,v,w=c[4],c[5],c[6] end
        c[10],c[13]=min(x,x+u)-r,max(x,x+u)+r
        c[11],c[14]=min(y,y+v)-r,max(y,y+v)+r
        c[12],c[15]=min(z,z+w)-r,max(z,z+w)+r
    end
end

local function staticPoints(k,x,y,z,px,py,pz,dx,dy,dz,budget)
    local contacts=k.contacts
    for iteration=1,budget do
        local xx,yy,zz=x,y,z
        for i=1,#contacts do
            local row=contacts[i]
            local c=row[1]
            if xx>c[10] and xx<c[13] and zz>c[12] and zz<c[15] and yy>c[11] and yy<c[14] then
                if c[9]==2 then
                    -- Keep planes in authored order with spheres and capsules.
                    local push=row[2]-((xx-c[1])*c[4]+(yy-c[2])*c[5]+(zz-c[3])*c[6])
                    if push>0 then
                        xx,yy,zz=xx+push*c[4],yy+push*c[5],zz+push*c[6]
                    end
                else
                    local a,b,d=xx-c[1],yy-c[2],zz-c[3]
                    local t=(a*c[4]+b*c[5]+d*c[6])*c[7]
                    if t<0 then t=0 elseif t>1 then t=1 end
                    a,b,d=a-c[4]*t,b-c[5]*t,d-c[6]*t
                    local d2=a*a+b*b+d*d
                    if (row.inside and d2>row[3]) or (not row.inside and d2<row[3]) then
                        local u,v,w=direction(a,b,d,dx,dy,dz)
                        local r=row[2]
                        xx,yy,zz=xx-a+u*r,yy-b+v*r,zz-d+w*r
                    end
                end
            end
        end
        if xx==x and yy==y and zz==z then break end
        if math.abs(xx-x)+math.abs(yy-y)+math.abs(zz-z)<1e-6 then break end
        local ax,ay,az
        if k.axis then
            ax,ay,az=constrain(xx,yy,zz,px,py,pz,dx,dy,dz,k.len,k.joint,k.axis)
        else
            ax,ay,az=fitCone(xx,yy,zz,px,py,pz,dx,dy,dz,k.len,k.joint)
        end
        if ax==x and ay==y and az==z then break end
        x,y,z=ax,ay,az
    end
    return x,y,z
end

-- Positions and history belong to different root frames. Transform the
-- previous two samples into today's frame before applying Verlet damping.
-- The bend target follows the old parent relative to the old root.
local function cacheRotation(q)
    local x,y,z,w=q[4],q[5],q[6],q[7]
    q[8],q[9],q[10]=1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)
    q[11],q[12],q[13]=2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)
    q[14],q[15],q[16]=2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)
end

local function simulateLocal(states,plan,output)
    local ch=states.chain
    local force=ch.force
    local fx,fy,fz=rotate(plan.inv,force[1],force[2],force[3])
    local a,b=plan.a,plan.b
    local a1,a2,a3,a4,a5,a6,a7,a8,a9=unpack(a,8,16)
    local b1,b2,b3,b4,b5,b6,b7,b8,b9=unpack(b,8,16)
    local px,py,pz=0,0,0
    local ax,ay,az=0,0,0
    local parent=states[1]
    local q=plan.rigid
    q[4],q[5],q[6],q[7]=0,0,0,1
    for n=2,#states do
        local k=states[n]
        local j=k.joint
        local x,y,z=k[1],k[2],k[3]
        local ux,uy,uz=k.ux,k.uy,k.uz
        local length=k.len
        local dx,dy,dz=rotate(q,ux,uy,uz)
        do
            local r=k.rest
            local d,h=j[3],j[2]
            local inertia=1-d
            local tx,ty,tz=x*(2-d)-r[1]*d,y*(2-d)-r[2]*d,z*(2-d)-r[3]*d
            local u,v,w=a1*tx+a2*ty+a3*tz,a4*tx+a5*ty+a6*tz,a7*tx+a8*ty+a9*tz
            local bx,by,bz=k[4],k[5],k[6]
            local sx,sy,sz=b1*bx+b2*by+b3*bz,b4*bx+b5*by+b6*bz,b7*bx+b8*by+b9*bz
            local gx,gy,gz=r[1],r[2],r[3]
            if ch.bend then gx,gy,gz=ax+dx*length,ay+dy*length,az+dz*length end
            k[4],k[5],k[6]=x,y,z
            ax,ay,az=a1*x+a2*y+a3*z,a4*x+a5*y+a6*z,a7*x+a8*y+a9*z
            x=u+inertia*(2*a[1]-b[1]-sx)+d*r[1]+fx
            y=v+inertia*(2*a[2]-b[2]-sy)+d*r[2]+fy
            z=w+inertia*(2*a[3]-b[3]-sz)+d*r[3]+fz
            x,y,z=x+(gx-x)*h,y+(gy-y)*h,z+(gz-z)*h
        end
        if k.rx then
            dx,dy,dz=rotate(q,k.rx,k.ry,k.rz)
            dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
        end
        x,y,z=fitCone(x,y,z,px,py,pz,dx,dy,dz,length,j)
        if #k.contacts>0 then x,y,z=staticPoints(k,x,y,z,px,py,pz,dx,dy,dz,8) end
        k[1],k[2],k[3]=x,y,z
        local i,jj,l,w
        if (ch.bend and n<#states) or (output and n>2) then
            local sx,sy,sz=direction(x-px,y-py,z-pz,ux,uy,uz)
            i,jj,l,w=swing(ux,uy,uz,sx,sy,sz)
        end
        if ch.bend and n<#states then q[4],q[5],q[6],q[7]=i,jj,l,w end
        if output then
            if n>2 then
                local out=output[parent.node]
                out[1],out[2],out[3]=px,py,pz
                multiply(out,i,jj,l,w,parent.rest)
            end
            if n==#states then
                local out=output[k.node]
                out[1],out[2],out[3]=x,y,z
                multiply(out,0,0,0,1,k.rest)
            end
        end
        px,py,pz=x,y,z
        parent=k
    end
end

-- One local projection of an ordinary strip. Reconstruct a swing only if
-- its successor has an authored cone or a zero-length reference.
local function stripAxis(states,n,q)
    local k=states[n]
    local x,y,z=k.rx or k.ux,k.ry or k.uy,k.rz or k.uz
    if n>2 and states.chain.bend then
        local p,b=states[n-1],states[n-2]
        local dx,dy,dz=direction(p[1]-b[1],p[2]-b[2],p[3]-b[3],p.ux,p.uy,p.uz)
        q[4],q[5],q[6],q[7]=swing(p.ux,p.uy,p.uz,dx,dy,dz)
        x,y,z=rotate(q,x,y,z)
    end
    return direction(x,y,z,k.ux,k.uy,k.uz)
end

local function fitStrip(states,plan,budget)
    local px,py,pz=0,0,0
    for n=2,#states do
        local k=states[n]
        local x,y,z=k[1],k[2],k[3]
        local dx,dy,dz=x-px,y-py,z-pz
        local d=dx*dx+dy*dy+dz*dz
        local j=k.joint
        local ax,ay,az
        if d<1e-14 or j[4]>-1 then
            ax,ay,az=stripAxis(states,n,plan.rigid)
            x,y,z=fitCone(x,y,z,px,py,pz,ax,ay,az,k.len,j)
        else
            local scale=k.len/sqrt(d)
            x,y,z=px+dx*scale,py+dy*scale,pz+dz*scale
        end
        if #k.contacts>0 then
            x,y,z=staticPoints(k,x,y,z,px,py,pz,ax or k.ux,ay or k.uy,az or k.uz,budget)
        end
        k[1],k[2],k[3]=x,y,z
        px,py,pz=x,y,z
    end
end

local function freshLocal(p,plan,base,current)
    for i=1,7 do plan.old[i],plan.older[i]=base[i],base[i] end
    for _,states in ipairs(p.chains) do
        local first=states[1]
        first[1],first[2],first[3]=0,0,0
        for i=2,#states do
            local k=states[i]
            local v=current[k.node]
            k[1],k[2],k[3]=v[1],v[2],v[3]
            k[4],k[5],k[6]=v[1],v[2],v[3]
            for _,row in ipairs(k.contacts) do
                local c=row[1]
                c.extent=max(c.extent or 0,row[2]+1e-6)
            end
        end
    end
end

function M.beginLocal(p,poses,current)
    local plan=localStripPlan(p)
    if plan then
        freshLocal(p,plan,poses[plan.root],current)
        plan.groups={}
        for i,node in ipairs(p.def.sources) do plan.groups[i]={node,bones={}} end
        plan.spare={}
        for _,bone in ipairs(p.def.localBones) do plan.spare[bone[1]]={} end
    end
    return plan
end

function M.localStep(p,plan,poses,output)
    local base=poses[plan.root]
    local inv=plan.inv
    inv[4],inv[5],inv[6],inv[7]=-base[4],-base[5],-base[6],base[7]
    localFrame(plan.a,inv,base,plan.old)
    localFrame(plan.b,inv,base,plan.older)
    cacheRotation(plan.a)
    cacheRotation(plan.b)
    plan.old,plan.older=plan.older,plan.old
    for i=1,7 do plan.old[i]=base[i] end
    collider_points(p,poses)
    for _,c in ipairs(p.cols) do
        local r=c.extent
        if r then
            local x,y,z=rotate(inv,c[1]-base[1],c[2]-base[2],c[3]-base[3])
            local u,v,w=0,0,0
            if c[7]>0 or c[9]==2 then u,v,w=rotate(inv,c[4],c[5],c[6]) end
            c[1],c[2],c[3],c[4],c[5],c[6]=x,y,z,u,v,w
            pointBounds(c,r)
        end
    end
    for i=1,#p.chains do
        local states=p.chains[i]
        simulateLocal(states,plan,not states.linked and output)
    end
    local links=p.links
    -- Alternating the order limits bias at a shared middle strand.
    -- Only the linked chains revisit contacts. Finish with the full budget.
    for pass=1,plan.passes do
        local sweep=pass==1 and links or plan.second
        for i=1,#links do
            local row=sweep[i]
            if pass<=row.passes then linkProjection(row,plan.rest,row.combined) end
        end
        for i=1,#plan.linked do
            local states=plan.linked[i]
            if states.planeLinked then
                fitStrip(states,plan,8)
            elseif pass<=LOCAL_PASSES then
                fitStrip(states,plan,pass==LOCAL_PASSES and 8 or 2)
            end
        end
    end
    if output then
        stripFrames(p,plan.rest,output,true)
        if plan.authored then
            for i=1,#plan.linked do
                local states=plan.linked[i]
                if not states.localStrip then
                    publishChain(states.chain,states,plan.rest,output)
                end
            end
        end
    end
end

-- A complete, disjoint swung hierarchy can use the fixed tick's world
-- transforms directly at zero phase. Its external parent's motion cancels
-- in local space. Blended animation targets still need the anchor transform.
function M.directParents(def,allowAttached)
    if (def.nested and not allowAttached) or #def.rules>0 then return end
    local parents,seen={},{}
    local count=0
    for _,b in ipairs(def.localBones) do
        if b[5] or b[7] then return end
        parents[b[1]]=b[2]
    end
    for _,ch in ipairs(def.chains) do
        if ch.shareKey or (ch.attach and not allowAttached) then return end
        local root=ch.j[1][1][1]
        local parent=parents[root]
        if ch.attach then
            -- A solved parent cancels at local writeback only when the
            -- attachment is the actual parent of a rigid animated root.
            if not ch.root_swing or parent~=ch.attach or not seen[parent] then return end
        elseif ch.root_swing then
            if not parent or parents[parent] then return end
        else
            if parent then
                if parents[parent] or seen[root] then return end
                seen[root]=true
                count=count+1
            end
            parent=root
        end
        for n=ch.root_swing and 1 or 2,#ch.j do
            local joint=ch.j[n]
            local id=joint[1][1]
            if #joint[1]~=1 or parents[id]~=parent or seen[id] then return end
            seen[id]=true
            count=count+1
            parent=id
        end
    end
    if count~=#def.localBones then return end
    return true
end

-- Disjoint swung chains retain world-space inertia. Bind their static
-- contacts once and fuse cone fitting, motion history and final rotations.
local function canSwing(p)
    if p.def.dynamic or p.refits.capsules then return end
    for _,rows in ipairs(p.refits) do
        if rows.publish or not rows.chain.root_swing or rows.chain.attach or rows.chain.shareKey then return end
        for i=2,#rows do
            if rows[i].axis or rows[i].fullContacts or not rows[i].joint[8] then return end
        end
    end
    return true
end

local function compactColliders(def,ordinary)
    -- Only the ordinary integrator iterates every collider. Compact its
    -- masks and retain the original IDs for sharing swept body samples.
    local function copy(row)
        local out={}
        for k,v in pairs(row) do out[k]=v end
        return out
    end
    ordinary.cols={}
    local cols={}
    local function collider(idx)
        if not cols[idx] then
            cols[idx]=#ordinary.cols+1
            ordinary.cols[cols[idx]]=def.cols[idx]
        end
        return cols[idx]
    end
    for i,bar in ipairs(ordinary.dynamic or {}) do
        local row=copy(bar)
        row[1]=collider(bar[1])
        ordinary.dynamic[i]=row
    end
    for i,ch in ipairs(ordinary.chains) do
        local chain=copy(ch)
        chain.j={}
        for j,joint in ipairs(ch.j) do
            local row=copy(joint)
            row[7]={}
            for slot,idx in ipairs(joint[7]) do row[7][slot]=collider(idx) end
            chain.j[j]=row
        end
        ordinary.chains[i]=chain
    end
    -- Only external mounts can have survived both independent read sets.
    -- The map uses original collider numbers on the contact side.
    return cols
end

-- Split the two clocks only when their transforms are disjoint. Reuse the
-- projection graph, including the targets of bars attached to a link. A
-- shared external parent or body collider is an input, not a dependency.
function M.splitContacts(def)
    if not (def.dynamic or def.links) or def.shareable then return end
    local ordinary,swept=poseViews(def,true)
    if not ordinary then return end

    swept.sharedCols=compactColliders(def,ordinary)
    return ordinary,swept
end

function M.ordinaryViews(def)
    if not (def.links or def.dynamic) or #def.chains<2 then return end
    local views=poseViews(def,false,true)
    if not views then return end
    for _,part in ipairs(views) do
        local columns=compactColliders(def,part)
        part.bodyIds={}
        for source,index in pairs(columns) do part.bodyIds[index]=source end
        -- A disconnected strand still uses its parent's ordinary predictions.
        if #part.chains>0 and not part.dynamic and not part.links then part.links={} end
    end
    return views
end

local function bindPredictor(rows)
    local states=rows.states
    states[1].node=rows.chain.j[1][1][1]
    for i=2,#rows do
        local edge,k=rows[i],states[i]
        k.node,k.joint,k.contacts=edge.joint[1][1],edge.joint,edge.contacts
    end
end

function M.bindSwing(p)
    if not canSwing(p) then return end
    local work={}
    for _,rows in ipairs(p.refits) do
        if rows.linked then work[#work+1]=rows end
        rows.leaf=not rows.states.bar and not rows.linked and #rows==2
        bindPredictor(rows)
        for i=2,#rows do
            for _,r in ipairs(rows[i].contacts) do
                local c=r[1]
                c.extent=max(c.extent or 0,r[2]+1e-6)
            end
        end
    end
    for _,row in ipairs(p.links) do
        if row.edges then row.a.swingStrip,row.b.swingStrip=true,true end
    end
    return work
end

-- A single free segment has no downstream bend or correction pass. Keep
-- its reference frame in registers and publish both rotations together.
local function predictLeaf(rows,poses,output)
    local states,ch=rows.states,rows.chain
    local root,k=states[1],states[2]
    local base,target=poses[root.node],poses[k.node]
    local px,py,pz=base[1],base[2],base[3]
    local tx,ty,tz=target[1],target[2],target[3]
    local ux,uy,uz=tx-px,ty-py,tz-pz
    local length=sqrt(ux*ux+uy*uy+uz*uz)
    if length<1e-7 then ux,uy,uz=0,0,1
    else
        local inv=1/length
        ux,uy,uz=ux*inv,uy*inv,uz*inv
    end
    local j,force=k.joint,ch.force
    local damping,weight=j[3],j[2]
    local retain=1-damping
    local x=k[1]+(k[1]-k[4])*retain+(tx-k[7])*damping+force[1]
    local y=k[2]+(k[2]-k[5])*retain+(ty-k[8])*damping+force[2]
    local z=k[3]+(k[3]-k[6])*retain+(tz-k[9])*damping+force[3]
    k[4],k[5],k[6]=k[1],k[2],k[3]
    k[7],k[8],k[9]=tx,ty,tz
    if ch.bend then
        tx,ty,tz=root[1]+px-root[1]+ux*length,root[2]+py-root[2]+uy*length,root[3]+pz-root[3]+uz*length
    end
    root[1],root[2],root[3]=px,py,pz
    local dx,dy,dz=rotate(base,j[8],j[9],j[10])
    dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
    x,y,z=fitCone(x+(tx-x)*weight,y+(ty-y)*weight,z+(tz-z)*weight,px,py,pz,dx,dy,dz,length,j)
    if #k.contacts>0 then
        k.len=length
        x,y,z=staticPoints(k,x,y,z,px,py,pz,dx,dy,dz,8)
    end
    k[1],k[2],k[3]=x,y,z
    if output then
        local sx,sy,sz=direction(x-px,y-py,z-pz,ux,uy,uz)
        local a,b,c,w=swing(ux,uy,uz,sx,sy,sz)
        if w==0 or length<1e-7 then return publishChain(ch,states,poses,output) end
        local first,last=output[root.node],output[k.node]
        first[1],first[2],first[3]=px,py,pz
        last[1],last[2],last[3]=x,y,z
        multiply(first,a,b,c,w,base)
        multiply(last,a,b,c,w,target)
    end
end

local function fitSwing(rows,poses,predict,output)
    local ch,states,q=rows.chain,rows.states,rows.rotation
    local force=ch.force
    local parent=states[1]
    local prev=poses[parent.node]
    local px,py,pz=prev[1],prev[2],prev[3]
    local ax,ay,az=parent[1],parent[2],parent[3]
    local rx,ry,rz=ax,ay,az
    local pxRoot,pyRoot,pzRoot=px,py,pz
    parent[1],parent[2],parent[3]=px,py,pz
    if rows.independent then rows[1][1],rows[1][2],rows[1][3]=px,py,pz end
    q[4],q[5],q[6],q[7]=0,0,0,1
    for n=2,#states do
        local k=states[n]
        local j=k.joint
        local target=poses[k.node]
        local x,y,z=k[1],k[2],k[3]
        if predict then
            local tx,ty,tz=target[1],target[2],target[3]
            local u,v,w=tx-prev[1],ty-prev[2],tz-prev[3]
            local length2=u*u+v*v+w*w
            k.len=sqrt(length2)
            if length2<1e-14 then
                k.ux,k.uy,k.uz=0,0,1
            else
                local inv=1/k.len
                k.ux,k.uy,k.uz=u*inv,v*inv,w*inv
            end
            if j[8] then k.rx,k.ry,k.rz=rotate(prev,j[8],j[9],j[10]) end
            local d,h=j[3],j[2]
            local retain,acceleration=1-d,1
            if states.timeRatio or states.lastRatio then
                local ratio=states.timeRatio or 1
                acceleration=ratio*ratio
                d=1-max(0,min(1,retain))^ratio
                -- A prior contact displacement is part of Verlet history.
                -- Do not amplify a correction after a very short frame.
                retain=(1-d)*min(2,ratio/(states.lastRatio or 1))
                h=1-max(0,min(1,1-h))^acceleration
            end
            local vx=x+(x-k[4])*retain+(tx-k[7])*d+force[1]*acceleration
            local vy=y+(y-k[5])*retain+(ty-k[8])*d+force[2]*acceleration
            local vz=z+(z-k[6])*retain+(tz-k[9])*d+force[3]*acceleration
            k[4],k[5],k[6]=x,y,z
            k[7],k[8],k[9]=tx,ty,tz
            if ch.bend then
                local dx,dy,dz=k.ux,k.uy,k.uz
                if n>2 then dx,dy,dz=rotate(q,dx,dy,dz) end
                tx,ty,tz=ax+pxRoot-rx+dx*k.len,ay+pyRoot-ry+dy*k.len,az+pzRoot-rz+dz*k.len
                ax,ay,az=x,y,z
            end
            x,y,z=vx+(tx-vx)*h,vy+(ty-vy)*h,vz+(tz-vz)*h
        end
        local ux,uy,uz=k.ux,k.uy,k.uz
        local dx,dy,dz=k.rx,k.ry,k.rz
        if not dx then
            dx,dy,dz=ux,uy,uz
            if n>2 and ch.bend then dx,dy,dz=rotate(q,dx,dy,dz) end
        elseif n==2 or not ch.bend then
            if predict then
                dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
                k.rx,k.ry,k.rz=dx,dy,dz
            end
        else
            dx,dy,dz=rotate(q,dx,dy,dz)
            dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
        end
        x,y,z=fitCone(x,y,z,px,py,pz,dx,dy,dz,k.len,j)
        if #k.contacts>0 then x,y,z=staticPoints(k,x,y,z,px,py,pz,dx,dy,dz,8) end
        k[1],k[2],k[3]=x,y,z
        if rows.independent then
            -- An early-out can leave a sub-threshold correction in the
            -- particles. Publish the last completed fit in that case.
            local edge=rows[n]
            edge[1],edge[2],edge[3]=x,y,z
        end
        if output or (ch.bend and n<#states) then
            local sx,sy,sz=direction(x-px,y-py,z-pz,ux,uy,uz)
            local i,b,c,w=swing(ux,uy,uz,sx,sy,sz)
            if ch.bend then q[4],q[5],q[6],q[7]=i,b,c,w end
            if output then
                local out=output[parent.node]
                out[1],out[2],out[3]=px,py,pz
                multiply(out,i,b,c,w,prev)
                if n==#states then
                    if w==0 or k.len<1e-7 then
                        publishChain(ch,states,poses,output)
                    else
                        out=output[k.node]
                        out[1],out[2],out[3]=x,y,z
                        multiply(out,i,b,c,w,target)
                    end
                end
            end
        end
        parent,prev=k,target
        px,py,pz=x,y,z
    end
end

local function worldBounds(cols)
    for _,c in ipairs(cols) do
        local r=c.extent
        if r then pointBounds(c,r) end
    end
end

-- A bridge whose endpoints sit at the joint origins can borrow the
-- ordinary world-space predictor. The contact kernel retains ownership of
-- its sweep, candidate sets, and impulses. Both use the same particles.
local function copyBodyColliders(fast)
    local p=fast.contacts
    for _,i in ipairs(p.colliders) do
        local src,c=p.cols[i],fast.cols[i]
        c[1],c[2],c[3]=src[1],src[2],src[3]
        local x,y,z=src[4],src[5],src[6]
        c[4],c[5],c[6]=x,y,z
        local length=x*x+y*y+z*z
        c[7]=src[9]==1 and length>1e-12 and 1/length or 0
        c[8],c[9],c.inside=src[8],src[9],src.inside
    end
end
function M.bindSwingContacts(p,over)
    if not p.def.links or not M.directParents(p.def) then return end
    local def={chains=p.order,links=p.def.links,cols=p.def.cols}
    local g={def=def,chains=p.chains,cols={},contacts=p}
    for i=1,#def.cols do g.cols[i]={} end
    copyBodyColliders(g)
    g.refits=bindRefits(g,over)
    if not canSwing(g) then return end
    bindLinks(g)
    for _,bar in ipairs(p.activeDynamic) do
        bar.ownerA.dynamicChain.bar=true
        bar.ownerB.dynamicChain.bar=true
        for _,hit in ipairs(bar.hits) do hit.state.dynamicChain.bar=true end
    end
    for _,rows in ipairs(g.refits) do
        rows.states.lastRatio=nil
        for i=2,#rows.states do
            local k=rows.states[i]
            k[4],k[5],k[6]=k[1],k[2],k[3]
        end
    end
    g.swingPlan=M.bindSwing(g)
    g.barOnly={}
    for _,rows in ipairs(g.refits) do
        if rows.states.bar and not rows.linked then
            g.barOnly[#g.barOnly+1]=rows
        end
    end
    return g
end

function M.swingStep(p,poses,over,historyOnly)
    local groups=p.refits
    if p.projectBars then copyBodyColliders(p) end
    worldBounds(p.cols)
    for i=1,#groups do
        local rows=groups[i]
        if rows.leaf and not rows.states.timeRatio and not rows.states.lastRatio then
            predictLeaf(rows,poses,not historyOnly and over)
        else fitSwing(rows,poses,true,not historyOnly and not rows.linked and over) end
    end
    prepareLinks(p,poses)
    local work=p.swingPlan
    local passes=groups.passes
    for pass=1,passes do
        for i=1,#p.links do
            linkProjection(p.links[i],poses)
        end
        if p.projectBars then
            p.projectBars(pass)
            for _,rows in ipairs(p.barOnly) do
                if rows.states.dynamicDirty then
                    fitSwing(rows,poses,false,over)
                    rows.states.dynamicDirty=nil
                end
            end
        end
        for i=1,#work do
            local rows=work[i]
            fitSwing(rows,poses,false,not historyOnly and pass==passes and not rows.states.swingStrip and over)
        end
    end
    if p.projectBars then
        for _,rows in ipairs(groups) do
            local states=rows.states
            states.lastRatio=states.timeRatio
            states.dynamicDirty=nil
        end
    end
    if historyOnly then return end
    if p.stripRows then stripFrames(p,poses,over,true) end
end

-- Subsets borrow live particles and immutable link definitions. World-space
-- batches also share this tick's colliders. Local strips rotate a private
-- copy, so two different roots can safely refer to the same body collider.
local function bindBarFrames(g,rows)
    if #g.stripRows==0 then return end
    local reads={}
    for _,bar in ipairs(rows.bars) do
        local c=bar.shape
        if c[3]~=0 or c[4]~=0 or c[5]~=0 or
            (c[10]==1 and (c[6]~=0 or c[7]~=0 or c[8]~=0)) then
            reads[c[1]]=true
        end
    end
    for _,ch in ipairs(g.order) do
        if ch.attach then reads[ch.attach]=true end
    end
    if not next(reads) then return end
    -- Mount owners publish their swing during fitting. A clear last
    -- projection keeps their twist and only the remaining rows need work.
    local mounts,remaining={},{}
    for _,row in ipairs(g.stripRows) do
        local list=reads[row[5]] and mounts or remaining
        list[#list+1]=row
    end
    if #mounts>0 then rows.mounts,rows.remaining=mounts,remaining end
end

local function ordinaryGroup(p,g)
    local rows={active={},passes=p.refits.passes,capsules=g.capsules,
                localSpace=not (g.bars or g.nested or g.capsules or g.stripSamples)}
    local def={chains=g.order,cols=p.def.cols,localBones={},sources=p.def.sources,rules={}}
    if g.bars then
        def.dynamic={}
        rows.bars={}
        for _,i in ipairs(g.bars) do
            def.dynamic[#def.dynamic+1]=p.def.dynamic[i]
            rows.bars[#rows.bars+1]=p.refits.bars[i]
        end
        bindBarFrames(g,rows)
    end
    for _,i in ipairs(g.indices) do
        local row=p.refits[i]
        rows[#rows+1]=row
        if row.publish or row.chain.root_swing then rows.localSpace=false end
        for j=2,#row do
            if row[j].axis or row[j].fullContacts then rows.localSpace=false end
        end
    end
    g.def,g.cols,g.nodes,g.refits=def,p.cols,p.nodes,rows
    g.stripFeedback=def.dynamic or g.nested
end

local function bindLocalGroup(g,poses,current)
    if not g.refits.localSpace or #g.links==0 then return end
    -- Allocate only the colliders referenced by this group. A collider
    -- mounted on another group does not invalidate this local frame.
    local definitions,localCols,byId={},{},{}
    for _,ch in ipairs(g.order) do
        for n=2,#ch.j do
            for _,idx in ipairs(ch.j[n][7]) do
                if not byId[idx] then
                    local col={}
                    byId[idx]=col
                    localCols[#localCols+1]=col
                    definitions[#definitions+1]=g.def.cols[idx]
                end
            end
        end
    end
    local all=g.def.cols
    g.def.cols=definitions
    local plan=localStripPlan(g)
    if not plan then
        g.def.cols=all
        return
    end
    for _,states in ipairs(g.chains) do
        for n=2,#states do
            local k=states[n]
            local contacts={}
            for i,idx in ipairs(k.joint[7]) do
                local row=k.contacts[i]
                contacts[i]={byId[idx],row[2],row[3],row[4]}
            end
            k.contacts=contacts
        end
    end
    g.cols=localCols
    freshLocal(g,plan,poses[plan.root],current)
    local output={}
    for _,bone in ipairs(g.def.localBones) do output[bone[1]]={} end
    g.localOutput,g.localPlan=output,plan
    return true
end

-- Chains without a shared rest space keep world-space inertia. Cache the
-- edge geometry during prediction, so an ordered correction needs no second
-- walk through the pose and no new temporary branch or axis tables.
local function bindWorld(g)
    g.world=#g.links>0 or g.bars~=nil
    for _,rows in ipairs(g.refits) do
        local ch=rows.chain
        -- A pinned and a swinging strand use the same predictor when their
        -- root is external. Keep projection order and all downstream reads.
        local independent=rows.linked and not (rows.publish or rows.parent or rows.restoreRoot or ch.attach)
        if ch.attach then
            rows.branch,rows.delta,rows.mount={},{},{}
            for _,j in ipairs(ch.j) do rows.branch[j[1][1]]={} end
        end
        for n=2,#rows do
            local edge=rows[n]
            if edge.axis then independent=false end
            for _,contact in ipairs(edge.contacts) do
                local col=contact[1]
                -- For containment the admissible radius shrinks with the
                -- particle. Rejecting an exterior point by AABB would lose
                -- exactly the contacts this mask is intended to restore.
                if col.inside and col[9]~=2 then
                    col.extent=0
                    local radius=max(0,col[8]-edge.joint[6])
                    contact.inside=true
                    contact[2],contact[3]=radius,radius*radius
                    rows.inside=true
                else
                    col.extent=max(col.extent or 0,math.abs(contact[2])+1e-6)
                end
            end
        end
        if independent then
            bindPredictor(rows)
            rows.independent=true
        end
    end
    for _,link in ipairs(g.links) do
        if link.edges then link.a.worldStrip,link.b.worldStrip=true,true end
    end
end

local function fitWorld(rows,poses,over,project)
    local ch,states,q=rows.chain,rows.states,rows.rotation
    if ch.attach then
        local src,dst=poses[ch.attach],over[ch.attach]
        local mount=rows.mount
        if not project or not (mount[1]==dst[1] and mount[2]==dst[2] and mount[3]==dst[3] and
            mount[4]==dst[4] and mount[5]==dst[5] and mount[6]==dst[6] and mount[7]==dst[7]) then
            local delta=frameDelta(src,dst,rows.delta)
            for id,out in pairs(rows.branch) do movePose(poses[id],src,dst,delta,out) end
            copyValues(mount,dst,7)
        end
        poses=rows.branch
    end
    local emit=rows.publish and ch.root_swing
    local node=ch.j[1][1][1]
    local prev=poses[node]
    local base=not ch.root_swing and over[node]
    if not (base and base[1]) then base=prev end
    local px,py,pz=base[1],base[2],base[3]
    local root=states[1]
    local ax,ay,az=root[1],root[2],root[3]
    local rx,ry,rz=ax,ay,az
    root[1],root[2],root[3]=px,py,pz
    root[4],root[5],root[6]=px,py,pz
    root[7],root[8],root[9]=prev[1],prev[2],prev[3]
    rows[1][1],rows[1][2],rows[1][3]=px,py,pz
    rows.first=2
    q[4],q[5],q[6],q[7]=0,0,0,1
    local force=ch.force
    for n=2,#rows do
        local edge=rows[n]
        local k,j=edge.k,edge.joint
        local target=poses[j[1][1]]
        local tx,ty,tz=target[1],target[2],target[3]
        local u,v,w=tx-prev[1],ty-prev[2],tz-prev[3]
        local length=sqrt(u*u+v*v+w*w)
        local ux,uy,uz=direction(u,v,w,0,0,1)
        edge.length,edge.len=length,length
        edge.ux,edge.uy,edge.uz=ux,uy,uz
        edge.inputX,edge.dx,edge.count=nil,nil,nil
        local dx,dy,dz=ux,uy,uz
        if ch.bend and n>2 then dx,dy,dz=rotate(q,ux,uy,uz) end
        local x,y,z=k[1],k[2],k[3]
        if not project then
            local damping,h=j[3],j[2]
            local vx=x+(x-k[4])*(1-damping)+(tx-k[7])*damping+force[1]
            local vy=y+(y-k[5])*(1-damping)+(ty-k[8])*damping+force[2]
            local vz=z+(z-k[6])*(1-damping)+(tz-k[9])*damping+force[3]
            k[4],k[5],k[6]=x,y,z
            if ch.bend then
                tx,ty,tz=ax+root[1]-rx+dx*length,ay+root[2]-ry+dy*length,az+root[3]-rz+dz*length
                ax,ay,az=x,y,z
            end
            x,y,z=vx+(tx-vx)*h,vy+(ty-vy)*h,vz+(tz-vz)*h
        end
        k[7],k[8],k[9]=target[1],target[2],target[3]
        if j[8] then
            edge.rx,edge.ry,edge.rz=rotate(prev,j[8],j[9],j[10])
            dx,dy,dz=rotate(q,edge.rx,edge.ry,edge.rz)
            dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
        end
        if edge.axis then
            edge.ax,edge.ay,edge.az=rotate(prev,j[14],j[15],j[16])
            edge.axis[1],edge.axis[2],edge.axis[3]=rotate(q,edge.ax,edge.ay,edge.az)
            if edge.axis.hinge then hingeBasis(edge.axis,dx,dy,dz) end
            x,y,z=constrain(x,y,z,px,py,pz,dx,dy,dz,length,j,edge.axis)
        else
            x,y,z=fitCone(x,y,z,px,py,pz,dx,dy,dz,length,j)
        end
        if not edge.noContacts then
            x,y,z=staticPoints(edge,x,y,z,px,py,pz,dx,dy,dz,8)
        end
        edge[1],edge[2],edge[3]=x,y,z
        k[1],k[2],k[3]=x,y,z
        if emit or (ch.bend and n<#rows) then
            local sx,sy,sz=direction(x-px,y-py,z-pz,ux,uy,uz)
            local i,b,c,w=swing(ux,uy,uz,sx,sy,sz)
            if ch.bend then q[4],q[5],q[6],q[7]=i,b,c,w end
            if emit then
                local out=over[ch.j[n-1][1][1]]
                out[1],out[2],out[3]=prev[1]+px-prev[1],prev[2]+py-prev[2],prev[3]+pz-prev[3]
                multiply(out,i,b,c,w,prev)
                if n==#rows then
                    if w==0 or length<1e-7 then
                        publishChain(ch,states,poses,over)
                    else
                        out=over[j[1][1]]
                        out[1],out[2],out[3]=target[1]+x-target[1],target[2]+y-target[2],target[3]+z-target[3]
                        multiply(out,i,b,c,w,target)
                    end
                end
            end
        end
        prev,px,py,pz=target,x,y,z
    end
    if rows.publish and not emit then publishChain(ch,states,poses,over) end
end

local function correctWorld(rows,g,poses,over)
    if rows.independent then
        fitSwing(rows,poses,false)
    elseif rows.chain.attach or rows.inside then
        -- Rebuild moving branches and enforce mixed containment masks in order.
        fitWorld(rows,poses,over,true)
    else
        refitRows(rows,g,poses,over)
    end
end

local function stepWorld(g,poses,over,historyOnly)
    local groups=g.refits
    for i=1,#groups do
        local rows=groups[i]
        if rows.independent then fitSwing(rows,poses,true)
        else fitWorld(rows,poses,over,false) end
    end
    prepareLinks(g,poses)
    local complete=true
    for pass=1,groups.passes do
        local residual=projectGroups(g,poses)
        if residual<1e-6 then
            complete=false
            break
        end
        for i=1,#groups do correctWorld(groups[i],g,poses,over) end
        if g.nested and pass<groups.passes then stripFrames(g,poses,over) end
    end
    local remaining
    if groups.bars then remaining=fitBars(g,poses,over,correctWorld) end
    if historyOnly then return end
    -- Strip twist can write the positions only after a complete sweep.
    -- For a sub-threshold correction retain the last fully fitted positions.
    local strips=complete and not g.stripFeedback and stripFrames(g,poses,over,true)
    for i=1,#groups do
        local rows=groups[i]
        if not rows.publish and not (strips and rows.states.worldStrip) then
            publishChain(rows.chain,rows,poses,over)
        end
    end
    if not strips and (not remaining or #remaining>0) then
        stripFrames(g,poses,over,false,remaining)
    end
end

local function ordinaryComponents(p)
    if p.components then return p.components,p.byChain,p.owner end
    local groups,byChain,owner=linkComponents(p)
    for _,g in ipairs(groups) do ordinaryGroup(p,g) end
    return groups,byChain,owner
end

-- A penetrating capsule at spawn may move an entire connected component.
-- Keep other components at their own rest pose until their first fixed tick.
-- The runtime consumes this same partition when binding the steady-state plan.
function M.refitComponents(p,poses,over)
    local groups,byChain,owner=ordinaryComponents(p)
    p.components,p.byChain,p.owner=groups,byChain,owner
    for _,g in ipairs(groups) do
        if g.bars or #g.links>0 then
            refitLinks(g,poses,over)
        else
            for _,rows in ipairs(g.refits) do
                if not rows.publish then publishChain(rows.chain,rows.states,poses,over) end
            end
        end
    end
end

function M.bindParts(p,poses,current)
    local groups,byChain,owner=ordinaryComponents(p)
    p.components,p.byChain,p.owner=nil,nil,nil
    local parts={localGroups={},general={},cols=p.cols}
    for _,b in ipairs(p.def.localBones) do
        local g=byChain[owner[b[1]]]
        if g then
            local bones=g.def.localBones
            bones[#bones+1]=b
            if b[5] or b[7] then g.refits.localSpace=false end
        end
    end
    -- Batch independent world-space groups together without widening their
    -- eligibility test or changing relative link order inside a component.
    local fast={chains={},order={},indices={},links={},stripRows={}}
    for _,g in ipairs(groups) do
        if canSwing(g) then
            g.fast=true
            for _,row in ipairs(g.links) do fast.links[#fast.links+1]=row end
            for _,row in ipairs(g.stripRows) do fast.stripRows[#fast.stripRows+1]=row end
            if g.stripSamples then
                fast.stripSamples=fast.stripSamples or {}
                for _,v in ipairs(g.stripSamples) do fast.stripSamples[#fast.stripSamples+1]=v end
            end
        elseif bindLocalGroup(g,poses,current) then
            parts.localGroups[#parts.localGroups+1]=g
        else
            parts.general[#parts.general+1]=g
        end
    end
    for i,g in ipairs(byChain) do
        if g.fast then
            fast.indices[#fast.indices+1]=i
            fast.order[#fast.order+1]=p.def.chains[i]
            fast.chains[#fast.chains+1]=p.chains[i]
        end
    end
    if #fast.indices>0 then
        ordinaryGroup(p,fast)
        fast.swingPlan=M.bindSwing(fast)
        parts.swing=fast
    end
    for _,g in ipairs(parts.general) do
        bindWorld(g)
        parts.world=true
    end
    return parts
end

function M.stepParts(parts,poses,over,historyOnly)
    if parts.swing then M.swingStep(parts.swing,poses,over,historyOnly)
    elseif parts.world then worldBounds(parts.cols) end
    for _,g in ipairs(parts.localGroups) do
        local plan=g.localPlan
        local output=not historyOnly and (g.relative and over or g.localOutput)
        M.localStep(g,plan,poses,output)
        if output and not g.relative then
            local base=poses[plan.root]
            for _,bone in ipairs(g.def.localBones) do
                local id=bone[1]
                local src,dst=output[id],over[id]
                dst[1],dst[2],dst[3]=point(base,src[1],src[2],src[3])
                multiply(dst,base[4],base[5],base[6],base[7],src)
            end
        end
    end
    for _,g in ipairs(parts.general) do
        if g.world then
            stepWorld(g,poses,over,historyOnly)
        else
            -- A disconnected branch only needs its prediction and output.
            for _,rows in ipairs(g.refits) do
                fitWorld(rows,poses,over,false)
                if not rows.publish and not historyOnly then
                    publishChain(rows.chain,rows.states,poses,over)
                end
            end
        end
    end
end

function M.step(obj,poses,reset,bucket,intermediate,historyOnly)
    -- Only a bound single-profile unit owns this direct writeback plan.
    local single=obj.profiles[1]
    if single and not reset and (single.swingPlan or single.parts) then
        collider_points(single,poses)
        if single.parts then M.stepParts(single.parts,poses,obj.overrides,historyOnly)
        else M.swingStep(single,poses,obj.overrides,historyOnly) end
        return obj.overrides
    end
    for _,p in ipairs(obj.profiles) do
        collider_points(p,poses)
        if (p.def.links or p.def.dynamic) and not p.refits then
            p.refits=bindRefits(p,obj.overrides)
        end
        for n,ch in ipairs(p.def.chains) do
            -- Standalone callers can pass a plain tick bucket with no actor census.
            if bucket and ch.shareKey and (not bucket.scope or bucket.scope[ch.shareKey]) then
                sharedIntegrate(p,n,poses,obj.overrides,reset,bucket,intermediate)
            else
                if p.history then p.history[n]=nil end
                local defer=(p.refits and not p.refits[n].publish) or (historyOnly and p.skipHistory)
                integrate(ch,p.chains[n],p.cols,poses,obj.overrides,reset,false,defer)
            end
        end
        if p.def.links then prepareLinks(p,poses) end
        if p.def.links or p.def.dynamic then
            if p.refits.capsules or p.def.dynamic then
                M.refitComponents(p,poses,obj.overrides)
            else
                refitLinks(p,poses,obj.overrides)
            end
            if reset then
                -- A contact resolved on spawn must not inject Verlet velocity.
                for _,states in ipairs(p.chains) do
                    for _,k in ipairs(states) do k[4],k[5],k[6]=k[1],k[2],k[3] end
                end
            end
        end
    end
    return obj.overrides
end
return M

end)()
local profiles={}
-- A model owns its data resource. Its name is derived from its private unit ID.
local profilePrefix="mods/lc/ias_patch_physics/profiles/v1/"
local external, retryAt, warned, rejected = {}, {}, {}, {}
local clock=0
local function report(id,reason)
    if not warned[id] then
        warned[id]=true
        print("[IAS Physics] "..id.." "..tostring(reason))
    end
end
-- Old profiles keep the release solver, including its actor-scoped chain sharing.
-- Create the contact implementation only when the first opted-in unit binds.
local bindContacts
local function finiteTuple(row,width)
    if type(row)~="table" or #row~=width then return false end
    for i=1,width do
        local v=row[i]
        if type(v)~="number" or not (v>-math.huge and v<math.huge) then return false end
    end
    return true
end
local function checkGarmentAxis(axis)
    local points,kind,tangents=axis[4],axis[5] or 0,axis[6]
    assert(kind==0 or kind==1 or kind==2 or kind==3 or kind==4,"garment interpolation")
    if kind==3 or kind==4 then
        local previous=-math.huge
        for i=1,#points do
            local p=points[i]
            assert(finiteTuple(p,4) and p[1]>previous,"garment curve points")
            previous=p[1]
        end
    end
    if kind==2 or kind==3 then
        assert(type(tangents)=="table" and #tangents==#points,"garment curve slopes")
        for i=1,#points do assert(finiteTuple(tangents[i],3),"garment curve slope XYZ") end
    end
end
-- Preserve the author's contact order, including repeated valid contacts.
local function usableColliders(refs,cols)
    local removed=0
    for i=1,#refs do
        if cols[refs[i]] then
            if removed>0 then refs[i-removed]=refs[i] end
        else
            removed=removed+1
        end
    end
    for i=#refs,#refs-removed+1,-1 do refs[i]=nil end
    return removed
end

-- A damaged optional link must not stop the other chains in this unit.
local function usableLinks(def,id)
    if not def.links then return end
    local particles={}
    for _,ch in ipairs(def.chains) do
        -- Match the writable node map on both clocks. A fixed root may
        -- still appear here when a parent chain owns the same bone.
        local first=ch.root_swing and 1 or 2
        for i=first,#ch.j do particles[ch.j[i][1][1]]=true end
    end
    local removed=0
    local function finite(x) return type(x)=="number" and x>-math.huge and x<math.huge end
    local function valid(link)
        if type(link)~="table" then return false end
        local a,b=def.chains[link[1]],def.chains[link[2]]
        if not a or not b or a==b then return false end
        if not finite(link[3]) or not finite(link[4]) then return false end
        if link[6]==nil then link[6]={} end
        if type(link[6])~="table" then return false end
        for _,cap in ipairs(link[6]) do
            if type(cap)~="table" or not a.j[cap[1]] or not b.j[cap[1]]
                or not finite(cap[2]) or type(cap[3])~="table" then return false end
            for _,node in ipairs(cap[3]) do if not particles[node] then return false end end
        end
        return true
    end
    local links=def.links
    for i=1,#links do
        if valid(links[i]) then
            if removed>0 then links[i-removed]=links[i] end
        else
            removed=removed+1
        end
    end
    for i=#links,#links-removed+1,-1 do links[i]=nil end
    if #links==0 then def.links=nil end
    if removed>0 then print("[IAS Physics] "..id..": skipped invalid chain links: "..removed) end
end

local function checkResource(resource,id)
    assert(type(resource)=="table" and (resource.version==1 or resource.version==2 or resource.version==3) and resource.unit==id,"profile version or unit ID")
    local def=resource.definition
    assert(type(def)=="table" and def.count>=1 and def.count==math.floor(def.count),"skeleton size")
    assert(def.count<math.huge and (not def.fixed_dt or
        (def.fixed_dt>0 and def.fixed_dt<math.huge)),"invalid physics clock or node count")
    assert((resource.version==3 and def.poseVersion==2) or
        (resource.version~=3 and def.poseVersion==nil),"unsupported garment pose profile")
    local function node(n)
        assert(type(n)=="number" and n>=1 and n<=def.count and math.floor(n)==n,"node index")
        return n
    end
    local known={}
    for _,n in ipairs(def.sources) do known[node(n)]=true end
    for _,b in ipairs(def.localBones) do
        assert(not known[node(b[1])] and known[b[2]] and type(b[6])=="string","invalid local hierarchy")
        assert(finiteTuple(b[3],3) and finiteTuple(b[4],4) and (not b[5] or def.rules[b[5]]),"invalid rest pose")
        known[b[1]]=true
    end
    assert(#def.localBones>0 and (#def.chains>0 or #def.rules>0),"empty profile")
    local owned={}
    local lostContacts=0
    for _,ch in ipairs(def.chains) do
        assert(#ch.j>=2 and finiteTuple(ch.force,3),"invalid chain")
        if ch.segment_start~=nil or ch.segment_count~=nil then
            local first,count=ch.segment_start or 1,ch.segment_count or 0
            assert(type(first)=="number" and first>=1 and first==math.floor(first),"invalid segment start")
            assert(type(count)=="number" and count>=0 and count==math.floor(count) and
                (count==0 or first+count<=#ch.j),"invalid segment count")
            if count>0 then def.contactSolver=true end
        end
        -- A link added after export invalidates the independent Verlet
        -- snapshot. Keep the chain and give this instance its own history.
        if def.links or def.dynamic then ch.shareKey=nil end
        if ch.shareKey then
            assert(type(ch.shareKey)=="string" and #ch.shareKey==64 and type(ch.shareInputs)=="table" and #ch.shareInputs>0,"invalid shared chain")
            assert(not (def.nested or def.dynamic or ch.attach),"coupled shared chain")
            for _,id in ipairs(ch.shareInputs) do assert(known[node(id)],"unknown shared input") end
            assert(type(ch.shareColliders)=="table","missing shared collider map")
            if usableColliders(ch.shareColliders,def.cols)>0 then
                ch.shareKey=nil
            else
                def.shareable=true
            end
        end
        assert(not ch.attach or owned[ch.attach],"missing parent-chain attachment")
        for index,j in ipairs(ch.j) do
            assert(known[j[1][1]] and #j[1]==1,"unknown chain node")
            for n=2,6 do assert(j[n]>-math.huge and j[n]<math.huge,"invalid joint value") end
            if index>1 or ch.root_swing then owned[j[1][1]]=true end
            if j[7]==nil then j[7]={} end
            local removed=usableColliders(j[7],def.cols)
            if removed>0 then ch.shareKey=nil;lostContacts=lostContacts+removed end
        end
    end
    for _,c in ipairs(def.cols) do
        assert(known[c[1]] and known[c[2]],"unknown collider node")
        for n=3,10 do assert(c[n]>-math.huge and c[n]<math.huge,"invalid collider value") end
    end
    if def.poseVersion==2 then
        local order=def.poseChainOrder or {}
        assert(#order==#def.chains,"missing garment chain schedule")
        local scheduled={}
        for _,index in ipairs(order) do
            assert(def.chains[index] and not scheduled[index],"invalid garment chain schedule")
            scheduled[index]=true
        end
    end
    for _,r in ipairs(def.rules) do
        assert(#r.inputs>=1 and #r.inputs<=2 and #r.axes==3,"invalid pose rule")
        for _,j in ipairs(r.inputs) do node(j[1]);node(j[2]);assert(#j[3]==4,"neutral rotation") end
        for _,a in ipairs(r.axes) do
            assert(#a[4]>0,"empty pose curve")
            if def.poseVersion==2 then checkGarmentAxis(a) end
        end
        if def.poseVersion==2 then
            assert(known[node(r.target)],"unknown garment target")
            for _,input in ipairs(r.inputs) do
                assert(known[input[1]] and known[input[2]],"unknown garment input")
            end
        end
    end
    for _,row in ipairs(def.dynamic or {}) do
        local shape=assert(def.cols[row[1]],"unknown dynamic collider")
        assert(owned[shape[1]] and owned[shape[2]],"missing dynamic owner")
        for _,id in ipairs(row[2]) do assert(owned[id],"missing dynamic target") end
        for _,index in ipairs(row[3] or {}) do assert(def.cols[index],"missing body collider") end
        if row[4] then assert(known[row[4][1]],"unknown dynamic facing node") end
        if Solver.sweptBar(row,shape) then def.contactSolver=true end
    end
    usableLinks(def,id)
    if lostContacts>0 then print("[IAS Physics] "..id..": skipped missing collider references: "..lostContacts) end
    return def
end
local function profileFor(id)
    if not id then return end
    if profiles[id] then return profiles[id] end
    if external[id] then return external[id] end
    if (retryAt[id] or -1)>clock then return end
    retryAt[id]=clock+3
    local path=profilePrefix..id
    if not (IAS_HAS_LUA and IAS_HAS_LUA(path)) and not (E.Application.can_get and E.Application.can_get("lua",path)) then return end
    local ok,resource=pcall(require,path)
    if not ok then report(id,resource);return end
    if rejected[id]~=nil and rawequal(rejected[id],resource) then return end
    local valid,def=pcall(checkResource,resource,id)
    if not valid then rejected[id]=resource;report(id,def);return end
    rejected[id]=nil
    external[id]=def
    return def
end


local instances={}
local scanTime=1
local bus=require("mods/lc/ias_appearance/registry")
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

local function tickBucket(scope,index)
    if scope then
        local bucket=scope[index]
        if not bucket then bucket={scope=scope};scope[index]=bucket end
        return bucket
    end
end
-- Detach each captured sample from the solver before reusing its buffers.
-- The anchor and world rows never alias, so conversion can be done in place.
local function localizeSamples(s)
    if s.priorInput then
        anchorLocal(s,s.priorInput,s.prior,s.prior,s.relativeAnchors)
        s.priorInput=nil
    end
    if s.currentInput then
        anchorLocal(s,s.currentInput,s.current,s.current,s.relativeAnchors)
        s.currentInput=nil
    end
end
-- The anchor space of a simple branch cancels at writeback even when
-- another component needs a world frame. Exclude indirect consumers,
-- including passive intermediates and roots of attached chains.
local function bindRelativeBranches(s)
    local owner,bones,skip={},{},{}
    for _,a in ipairs(s.anchors) do
        if a.attach then skip[a]=true end
        for _,id in ipairs(a) do
            if owner[id] then skip[owner[id]],skip[a]=true,true end
            owner[id]=a
        end
    end
    for _,a in ipairs(s.anchors) do
        local parent=owner[a.attach]
        if parent then skip[parent]=true end
    end
    for _,b in ipairs(s.def.localBones) do
        local group,parent=owner[b[1]],owner[b[2]]
        bones[b[1]]=b
        if parent and group~=parent then
            -- Even legacy definitions without an explicit attachment can
            -- read a solved parent during final local-space conversion.
            skip[parent]=true
            if group then skip[group]=true end
        end
        if group then
            local boundary=not parent and (bones[b[2]] or (b[1]~=group.root and b[2]~=group.root))
            if b[5] or b[7] or boundary then skip[group]=true end
        end
    end
    local parents={}
    local identity={0,0,0,0,0,0,1}
    local relative,world,ids,roots={},{},{},{}
    for _,a in ipairs(s.anchors) do
        if not skip[a] and (not bones[a.root] or owner[a.root]==a) then
            relative[#relative+1]=a
            a.relative={}
            for i,id in ipairs(a) do
                ids[#ids+1]=id
                a.relative[i]={}
                local b=bones[id]
                if b and not owner[b[2]] then
                    roots[id]=b[2]
                    if id==a.root then
                        local r,q=b[3],b[4]
                        parents[id]=localPose({},{r[1],r[2],r[3],q[1],q[2],q[3],q[4]},identity)
                    else parents[id]=identity end
                end
            end
        else world[#world+1]=a end
    end
    if #relative>0 then
        s.relativeAnchors,s.worldAnchors=relative,world
        s.relativeIDs,s.rootInputs,s.rawParents=ids,roots,{}
    end
    return parents
end

-- Local components already produce anchor-space samples. Preserve those
-- coordinates in mixed snapshots and omit pose composition for their private
-- descendants. Collider mounts and parents of any other branch stay live.
local function bindLocalSamples(s,parts)
    if #parts.localGroups==0 then return end
    local omit,parents={},{}
    local identity={0,0,0,0,0,0,1}
    for _,g in ipairs(parts.localGroups) do
        for _,b in ipairs(g.def.localBones) do omit[b[1]]=true end
        if s.directParents then
            g.relative=true
            for _,b in ipairs(g.def.localBones) do parents[b[1]]=identity end
        end
    end
    for _,a in ipairs(s.anchors) do
        omit[a.root]=nil
    end
    for _,c in ipairs(s.def.cols) do omit[c[1]],omit[c[2]]=nil,nil end
    for i=#s.def.localBones,1,-1 do
        local b=s.def.localBones[i]
        if not omit[b[1]] then omit[b[2]]=nil end
    end
    s.fullPoseGroups=s.poseGroups
    s.poseGroups=selectPoseGroups(s.poseGroups,omit)
    if next(parents) then s.localNodes=parents end
end

local function step(s,dt,scope)
    if (s.directParents or s.relativeAnchors or s.reverseAnchors) and s.acc+dt<(s.def.fixed_dt or 1/60) then
        -- A render-only tick may recycle a previous animation buffer.
        localizeSamples(s)
    end
    local pose=sample(s)
    if #s.def.chains==0 then
        s.previous=pose
        writePose(s,pose,s.shown)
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

    if reset then
        if s.fullPoseGroups or s.stripPlan then
            -- The reset needs a complete pose. Only rigid descendants
            -- private to a local solver were omitted from this sample.
            local sampled={}
            for _,group in ipairs(s.poseGroups) do
                for _,b in ipairs(group.bones) do sampled[b[1]]=true end
            end
            s.poseGroups=s.fullPoseGroups or s.stripPlan.fullGroups
            s.fullPoseGroups,s.stripPlan,s.localNodes=nil,nil,nil
            for _,group in ipairs(s.poseGroups) do
                for _,b in ipairs(group.bones) do
                    local id=b[1]
                    if not sampled[id] then
                        local parent=pose[b[2]]
                        local row=compose(pose[id] or {},parent,b[3],b[4])
                        row.version=parent.version
                        pose[id]=row
                    end
                end
            end
        end
        s.sim=Solver.new({s.def})
        s.acc=0
        local p=s.sim.profiles[1]
        p.frameBodies=s.frameBodies
        local over=Solver.step(s.sim,pose,true,tickBucket(scope,0))
        p.frameBodies=nil
        s.current=anchorLocal(s,pose,over,s.current)
        if s.def.links or s.def.dynamic then
            s.stripPlan=Solver.beginLocal(p,pose,s.current)
            if s.stripPlan then
                s.stripPlan.fullGroups=s.poseGroups
                s.poseGroups=s.stripPlan.groups
            else
                p.swingPlan=Solver.bindSwing(p)
                if not p.swingPlan then p.parts=Solver.bindParts(p,pose,s.current) end
            end
            if (p.swingPlan or p.parts) and Solver.directParents(s.def) then
                -- Each root has a constant rest offset. In anchor space its
                -- external parent is just the inverse of that offset.
                local parents={}
                local identity={0,0,0,0,0,0,1}
                for _,b in ipairs(s.def.localBones) do
                    if over[b[1]] and not over[b[2]] then
                        local r,q=b[3],b[4]
                        local root={r[1],r[2],r[3],q[1],q[2],q[3],q[4]}
                        parents[b[1]]=localPose({},root,identity)
                    end
                end
                -- A pinned root has no output of its own. Only the first
                -- driven joint is relative to its identity anchor.
                for _,ch in ipairs(s.def.chains) do
                    if not ch.root_swing then parents[ch.j[2][1][1]]=identity end
                end
                s.directParents=parents
            elseif p.parts and Solver.directParents(s.def,true) then
                -- During in-place localization read each mount before
                -- converting its parent's world transform to anchor space.
                s.reverseAnchors={}
                for i=#s.anchors,1,-1 do
                    s.reverseAnchors[#s.reverseAnchors+1]=s.anchors[i]
                end
            elseif p.parts and not s.relativeParents then
                s.relativeParents=bindRelativeBranches(s)
            end
            if p.parts then bindLocalSamples(s,p.parts) end
        end
        s.prior=nil
        s.priorInput,s.currentInput=nil,nil
        if s.directParents or s.reverseAnchors then
            s.spare={}
            for id in pairs(over) do s.spare[id]={} end
        end
    else
        local carry=s.acc
        local steps=math.floor((carry+dt)/fixed+1e-7)
        s.acc=math.max(0,carry+dt-steps*fixed)
        for j=1,steps do
            local fraction=math.min(1,(fixed*j-carry)/dt)
            local input=pose
            if fraction~=1 then
                if not s.subA then reserveSubsteps(s,pose) end
                local scratch=s.lastFixed==s.subA and s.subB or s.subA
                input=interpolateInput(s.poseGroups,prev,pose,fraction,scratch)
            end
            if s.stripPlan then
                local output
                if j>=steps-1 then output=s.prior or s.stripPlan.spare end
                Solver.localStep(s.sim.profiles[1],s.stripPlan,input,output)
                if output then s.prior,s.current=s.current,output end
            else
                -- Only world-space predictions on the current raw sample
                -- may borrow a body. Interpolation and local fits are private.
                if s.frameBodies then s.sim.profiles[1].frameBodies=input==pose and s.frameBodies end
                local over=Solver.step(s.sim,input,false,tickBucket(scope,j),j<steps,j<steps-1)
                if j>=steps-1 then
                    if s.directParents or s.reverseAnchors then
                        s.sim.overrides=s.prior or s.spare
                        s.prior,s.current=s.current,over
                        s.priorInput,s.currentInput=s.currentInput,input
                        if fraction~=1 then
                            anchorLocal(s,input,over,over)
                            s.currentInput=nil
                        end
                    elseif s.relativeAnchors and fraction==1 then
                        -- Only coupled branches need their old display anchor.
                        -- Exchange independent output buffers without replacing
                        -- any parent row still read by an attached chain.
                        local out=anchorLocal(s,input,over,s.prior,s.worldAnchors)
                        for _,id in ipairs(s.relativeIDs) do
                            out[id],over[id]=over[id],out[id] or {}
                        end
                        s.prior,s.current=s.current,out
                        s.priorInput,s.currentInput=s.currentInput,input
                    else
                        s.prior,s.current=s.current,anchorLocal(s,input,over,s.prior)
                        if s.relativeAnchors then s.priorInput,s.currentInput=s.currentInput,nil end
                    end
                end
            end
            s.lastFixed=input
        end
    end
    s.previous=pose
    local phase=s.acc/fixed
    if s.reverseAnchors then
        if phase==0 and s.prior then
            if s.priorInput then
                writePose(s,s.priorInput,s.prior)
            else
                -- The spawn sample was stored in anchor space. Keep the
                -- new world sample intact for the following display tick.
                writePose(s,pose,anchorWorld(s,pose,nil,s.prior,0))
            end
            return
        end
        localizeSamples(s)
    elseif s.directParents then
        if phase==0 and s.prior then
            if s.priorInput then writePose(s,s.priorInput,s.prior,s.localNodes)
            else writePose(s,pose,s.prior,s.directParents) end
            return
        end
        localizeSamples(s)
    end
    if s.stripPlan or s.directParents then
        -- Each chain's interpolation frame cancels at parent-relative writeback.
        local out=s.current
        if s.prior then
            if phase==0 then out=s.prior
            else
                out=s.shown
                for _,bone in ipairs(s.def.localBones) do
                    local id=bone[1]
                    if s.current[id] then out[id]=blendPose(out[id] or {},s.prior[id],s.current[id],phase) end
                end
            end
        end
        writePose(s,s.stripPlan and s.stripPlan.rest or pose,out,s.directParents)
    else
        local parents=s.relativeParents
        if s.relativeAnchors then
            if phase~=0 then
                localizeSamples(s)
            elseif s.priorInput then
                parents=s.rawParents
                for id,parent in pairs(s.rootInputs) do parents[id]=s.priorInput[parent] end
            end
        end
        writePose(s,pose,anchorWorld(s,pose,s.prior,s.current,phase),parents)
    end
end
local function hex(u)return E.IdString64.to_hex(U.name_hash(u)):lower():match("(%x%x%x%x%x%x%x%x%x%x%x%x%x%x%x%x)$") end
-- A profile only serializes local bones and the animation sources it samples.
-- Prove independence once on the bound unit, including ancestry beyond those
-- sources. Never cache this decision on the shared resource or read last frame's
-- engine rotations in place of a potentially solved source/reference.
local function v2Route(u,def)
    local getParent=U.scene_graph_parent
    -- The legacy point solver has no root-swing particle owner or display
    -- recovery pass. Do not send coupled V2 profiles to it just because they
    -- have no new-style segment or dynamic-body opt-in.
    if not getParent or (not def.contactSolver and (def.dynamic or def.links)) then return "garment" end
    local localRows,targets,drivers,solved,physics={},{},{},{},{}
    local staticCols,localMounts,sweepReaders={},{},{}
    for _,b in ipairs(def.localBones) do localRows[b[1]]=b end
    for _,shape in ipairs(def.cols) do
        localMounts[shape[1]],localMounts[shape[2]]=localRows[shape[1]],localRows[shape[2]]
    end
    local nonlinear
    for i,r in ipairs(def.rules) do
        local target=r.target
        local b=localRows[target]
        if r.physical or not b or b[5]~=i or b[7] or targets[target] then return "garment" end
        targets[target]=true
        for _,axis in ipairs(r.axes) do if (axis[5] or 0)~=0 then nonlinear=true end end
        for _,pair in ipairs(r.inputs) do
            for j=1,2 do
                local n=pair[j]
                if localRows[n] then return "garment" end
                drivers[n]=true
            end
        end
    end
    for _,b in ipairs(def.localBones) do
        if b[5] and not targets[b[1]] then return "garment" end
    end
    for i,ch in ipairs(def.chains) do
        if def.poseChainOrder[i]~=i then return "garment" end
        if ch.attach then physics[ch.attach]=true end
        for j,joint in ipairs(ch.j) do
            local n=joint[1][1]
            physics[n]=true -- includes pinned roots used by the simulation
            if j>1 or ch.root_swing then solved[n]=true end
            if j>1 then for _,c in ipairs(joint[7]) do staticCols[c]=true end end
        end
    end
    for _,bar in ipairs(def.dynamic or {}) do
        -- The bar itself reads solved particles/overrides in dynamicEndpoints,
        -- not animated collider frames. Its body targets do read the sweep.
        for _,c in ipairs(bar[3] or {}) do staticCols[c]=true end
        if bar[4] then
            local n=bar[4][1];physics[n]=true
            if localMounts[n] then sweepReaders[n]=true end
        end
    end
    if def.dynamic and not def.links then
        for _,i in ipairs(def.tailRecovery or {}) do
            local n=def.chains[i].j[1][1][1]
            if localMounts[n] then sweepReaders[n]=true end
        end
    end
    for c in pairs(staticCols) do
        local shape=def.cols[c]
        physics[shape[1]],physics[shape[2]]=true,true
        sweepReaders[shape[1]],sweepReaders[shape[2]]=true,true
    end
    -- Check native parentage, including unsampled intermediates. A missing
    -- lookup, bad index, cycle or disagreement with authored data is unknown.
    local parents={}
    local function clear(n,forbidden,other)
        local seen={}
        while n~=0 do
            if forbidden[n] or (other and other[n]) or seen[n] then return false end
            seen[n]=true
            local parent=parents[n]
            if parent==nil then
                local ok,v=pcall(getParent,u,n)
                if not ok or type(v)~="number" or v < -1 or v>def.count or v~=math.floor(v) then return false end
                parent=v==-1 and 0 or v
                if localRows[n] and localRows[n][2]~=parent then return false end
                parents[n]=parent
            end
            n=parent
        end
        return true
    end
    for n in pairs(drivers) do if not clear(n,solved,targets) then return "garment" end end
    for n in pairs(targets) do if not clear(n,solved) then return "garment" end end
    for n in pairs(physics) do if not clear(n,targets) then return "garment" end end
    -- A stationary animation source is not proof that its observed display
    -- mount is stationary: a passive child may inherit a solved ancestor.
    for n in pairs(sweepReaders) do if not clear(n,solved) then return "garment" end end
    return nonlinear and "curve" or nil -- nil is the exact ordinary V1 route
end
-- These states have separate integration clocks and disjoint local writes.
-- Retain the complete definition for restore and publish the unit only once.
local function bindOrdinary(w,u,id,def,route,defer)
    local parts=Solver.ordinaryViews(def)
    if not parts then
        local state=newPoseState(w,u,id,def,step,route)
        state.deferUpdate=defer
        return state
    end
    local states,bodies={},{}
    for i,part in ipairs(parts) do
        local child=newPoseState(w,u,id,part,step,route)
        child.frameBodies=bodies
        child.deferUpdate=defer or i<#parts
        states[i]=child
    end
    return {w=w,u=u,id=id,def=def,step=stepViews,views=states,viewInputs={},frameBodies=bodies}
end

local function stepSplit(s,dt,scope)
    local a=s.ordinary
    a.step(a,dt,scope)
    s.contact.sampledInputs=a.viewInputs or a.previous
    s.contact.sampledCols=a.frameBodies or (not a.stripPlan and a.lastFixed==a.previous and a.sim.profiles[1].cols)
    s.contact.step(s.contact,dt,scope)
end

local function bind(w,u,id,def)
    for _,check in ipairs(def.guards or {}) do
        if not U.has_node(u,check[2]) or U.node(u,check[2])~=check[1] then
            report(id,"missing or mismatched source "..check[2]);return
        end
    end
    if U.num_scene_graph_items and U.num_scene_graph_items(u)~=def.count then
        report(id,"skeleton size mismatch");return
    end
    for _,b in ipairs(def.localBones) do
        if not U.has_node(u,b[6]) or U.node(u,b[6])~=b[1] then
            report(id,"missing or mismatched driven bone "..b[6]);return
        end
    end
    local route,selectRoute
    if def.poseVersion==2 and (def.links or def.dynamic) then
        -- Partition before choosing native or guided sampling. In
        -- particular, order and segment masks belong to the view that
        -- consumes them, not to every chain on the same unit.
        route,selectRoute="garment",v2Route
    elseif def.poseVersion==2 then
        route=v2Route(u,def)
    end
    if def.contactSolver or route=="garment" then
        local ok,result=pcall(function()
            bindContacts=bindContacts or require("mods/lc/ias_patch_physics/contact_runtime")
            if route~="garment" then
                local ordinary,swept=Solver.splitContacts(def)
                if ordinary then
                    local state=bindOrdinary(w,u,id,ordinary,route,true)
                    return {w=w,u=u,id=id,def=def,step=stepSplit,ordinary=state,
                            contact=bindContacts(w,u,id,swept,route,Solver)}
                end
            end
            return bindContacts(w,u,id,def,route,Solver,selectRoute)
        end)
        if ok then instances[u]=result else report(id,result) end
    else
        instances[u]=bindOrdinary(w,u,id,def,route)
    end
end
local function restore(s)
    if not U.alive(s.u) or hex(s.u)~=s.id then return end
    for _,b in ipairs(s.def.localBones) do
        if not b[7] then
            U.set_local_position(s.u,b[1],E.Vector3(unpack(b[3])))
            U.set_local_rotation(s.u,b[1],qengine(unpack(b[4])))
        end
    end
    W.update_unit(s.w,s.u)
end
-- Use a stable donor for common animation bones. Iteration order in a Lua
-- hash table changes with allocations, even with identical armor equipped.
local ordered={}
local function earlierPart(a,b)
    return a.id<b.id
end
local function update(_,dt,frameWorlds)
    if type(dt)~='number' or dt<=0 or dt~=dt then return end
    clock=clock+dt;scanTime=scanTime+dt
    local discoveryDue=scanTime>=.3
    if not next(instances) and not next(bus.physicsUnits) then
        if not discoveryDue then return end
        if #bus.lifeScan.members>0 and not next(bus.legacyTargets) then
            scanTime=0
            return
        end
    end
    local live=frameWorlds
    if not live then
        live={};for _,w in pairs(E.Application.worlds()) do live[w]=true end
    end
    for w in pairs(live) do
        if discoveryDue and (#bus.lifeScan.members==0) then
            for _,u in pairs(W.units(w)) do
                if not instances[u] and U.alive(u) then local id=hex(u);local def=profileFor(id);if def then bind(w,u,id,def) end end
            end
        elseif discoveryDue then
            -- Older appearance packages do not announce children. Query just their resource IDs.
            for id in pairs(bus.legacyTargets) do
                local def=profileFor(id)
                if def then
                    for _,u in pairs(W.units_by_resource(w,E.IdString64.from_hex(id))) do
                        if not instances[u] and U.alive(u) and hex(u)==id then bind(w,u,id,def) end
                    end
                end
            end
        end
    end
    if discoveryDue then scanTime=0 end
    for u,record in pairs(bus.physicsUnits) do
        if not live[record.world] or (not instances[u] and not U.alive(u)) then
            bus.physicsUnits[u]=nil
        elseif not instances[u] and (not record.retry or clock>=record.retry) then
            if U.alive(u) and hex(u)==record.id then
                record.retry=clock+3
                local def=profileFor(record.id)
                if def then bind(record.world,u,record.id,def) end
            else
                bus.physicsUnits[u]=nil
            end
        end
    end
    -- A shared snapshot is useful only if this actor has a second
    -- chain with the same export signature. Count within this update
    -- so that replacing a part immediately changes the eligible set.
    local scopes={}
    local linkedPeers=false
    for u,s in pairs(instances) do
        local rec=bus.physicsUnits[u]
        if rec and rec.actor and (s.def.shareable or s.def.links) then
            local world=scopes[s.w]
            if not world then world={};scopes[s.w]=world end
            local scope=world[rec.actor]
            if not scope then scope={};world[rec.actor]=scope end
            if s.def.links then
                if scope.linked then scope.components,linkedPeers=true,true end
                scope.linked=true
            elseif s.def.shareable then
                for _,ch in ipairs(s.def.chains) do
                    local key=ch.shareKey
                    if key then
                        if scope[key]==nil then scope[key]=false
                        else scope[key],scope.paired=true,true end
                    end
                end
            end
        end
    end
    for u,s in pairs(instances) do
        if not live[s.w] or not U.alive(u) or hex(u)~=s.id then
            instances[u]=nil
            local record=bus.physicsUnits[u]
            if record and record.world==s.w and record.id==s.id then bus.physicsUnits[u]=nil end
        elseif not s.retryAt or clock>=s.retryAt then
            ordered[#ordered+1]=s
        end
    end
    if linkedPeers then table.sort(ordered,earlierPart) end
    for i=1,#ordered do
        local s=ordered[i]
        ordered[i]=nil
        local rec=bus.physicsUnits[s.u]
        local scope
        if rec and rec.actor and (s.def.shareable or s.def.links) then
            local group=scopes[s.w][rec.actor]
            if group.paired or group.components then scope=group end
        end
        local ok,e=pcall(s.step,s,dt,scope)
        if not ok then s.retryAt=clock+3;s.previous=nil;pcall(restore,s);report(s.id,e) end
    end
end
local function stop()
    local live={};for _,w in pairs(E.Application.worlds()) do live[w]=true end
    for _,s in pairs(instances) do if live[s.w] then restore(s) end end
    instances={};scanTime=1;external={};retryAt={};warned={};rejected={};clock=0
end
local panel,compatClock,panelDelay
local function panelError(ctx,reason)
    if panel then pcall(panel.close) end
    if ctx and ctx.log then ctx.log("[IAS F4] "..tostring(reason)) end
end
return {name="IAS 物理与幻化",version="0.3.7.24",author="lc",
 on_enable=function(ctx) local ok,v=pcall(require,"mods/lc/ias_appearance/panel");if ok then panel=v else panelError(ctx,v) end end,
 on_update=function(ctx,dt,frameWorlds)
    if dt==nil then
        local now=os.clock()
        dt=compatClock and math.max(0,now-compatClock) or 0
        compatClock=now
        bus.missingHostDelta=true
    elseif compatClock then
        compatClock=nil
        bus.missingHostDelta=nil
    end
    if panelDelay then
        panelDelay=panelDelay-dt
        if panelDelay<=0 then panelDelay=nil end
    end
    if panel and not panelDelay then
        local ok,e=pcall(panel.update,dt)
        if not ok then panelError(ctx,e);panelDelay=.5 end
    end
    if bus.manual then bus.manual.update(dt) end
    update(ctx,dt,frameWorlds)
 end,
 on_disable=function() if bus.manual then bus.manual.stop() end;if panel then pcall(panel.close);panel=nil end;stop() end}

end
local descriptor={name="\073\065\083\032\231\137\169\231\144\134\228\184\142\229\185\187\229\140\150",author="\108\099",version="\048\046\051\046\055\046\050\052"}
local addon
function descriptor.on_enable(ctx)
    addon=addon or createAddon()
    addon.on_enable(ctx)
    descriptor.on_update=addon.on_update
    descriptor.on_disable=addon.on_disable
end
function descriptor.on_update(...) if addon then return addon.on_update(...) end end
function descriptor.on_disable(...) if addon then return addon.on_disable(...) end end
return descriptor
