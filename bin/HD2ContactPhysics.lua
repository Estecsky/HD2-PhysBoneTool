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
    for n,s in ipairs(profile.def.cols) do
        local c=profile.cols[n]
        c[1],c[2],c[3]=point(poses[s[1]],s[3],s[4],s[5])
        local bx,by,bz=point(poses[s[2]],s[6],s[7],s[8])
        c[4],c[5],c[6]=bx-c[1],by-c[2],bz-c[3]
        local length=c[4]^2+c[5]^2+c[6]^2
        c[7]=(s[10]==1 and length>1e-12) and 1/length or 0
        c[8]=s[9];c[9]=s[10];c.inside=s[11]
        if c[9]==2 then
            c[4],c[5],c[6]=direction(rotate(poses[s[1]],s[6],s[7],s[8]))
        end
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
            local gradient=distance>1e-7 and scale({dx,dy,dz},1/distance) or orthogonal(unit({sx,sy,sz},{0,1,0}))
            local push=scale(gradient,penetration/(1+wa*wa+wb*wb))
            shift(particle.state,push,1);shift(ownerA,push,-wa);shift(ownerB,push,-wb)
            residual=max(residual,penetration)
        end
    end
    return residual
end
local function projectGroups(p,poses,over)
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
    for _,entry in ipairs(p.def.dynamic or {}) do
        local c=p.def.cols[entry[1]]
        local frame=over[c[1]]
        local a={point(frame,c[3],c[4],c[5])}
        local b=c[10]==1 and {point(frame,c[6],c[7],c[8])} or a
        local owner=p.nodes[c[1]].state
        residual=max(residual,capsuleContacts(p,a,b,c[9],owner,owner,entry[2]))
    end
    return residual
end
local function constrain(x,y,z,px,py,pz,dx,dy,dz,length,j,axis)
    local a,b,c=direction(x-px,y-py,z-pz,dx,dy,dz)
    if axis then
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
        p.stripFeedback=def.dynamic
        for i=1,#def.cols do p.cols[i]={} end
        for i,ch in ipairs(def.chains) do
            if ch.attach then p.stripFeedback=true end
            local states={};p.chains[i]=states
            for n,j in ipairs(ch.j) do
                states[n]={}
                if n>1 then p.nodes[j[1][1]]={state=states[n],radius=j[6]} end
                if n>1 or ch.root_swing then for _,id in ipairs(j[1]) do obj.overrides[id]={} end end
            end
        end
    end
    return obj
end
local function integrate(ch,states,cols,poses,overrides,reset,project)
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
    local basis={0,0,0,0,0,0,1}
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
            local damping=j[3];local force=ch.force
            local cx=k[1]+(k[1]-k[4])*(1-damping)+(x-k[7])*damping+force[1]
            local cy=k[2]+(k[2]-k[5])*(1-damping)+(y-k[8])*damping+force[2]
            local cz=k[3]+(k[3]-k[6])*(1-damping)+(z-k[9])*damping+force[3]
            local gx,gy,gz=x,y,z
            if ch.bend then
                gx,gy,gz=previous[11]+states[1][1]-states[1][11]+dx*length,previous[12]+states[1][2]-states[1][12]+dy*length,previous[13]+states[1][3]-states[1][13]+dz*length
            end
            if j[8] then
                local rx,ry,rz=rotate(prev_target,j[8],j[9],j[10])
                dx,dy,dz=rotate(basis,rx,ry,rz)
                dx,dy,dz=direction(dx,dy,dz,ux,uy,uz)
            end
            cx,cy,cz=cx+(gx-cx)*j[2],cy+(gy-cy)*j[2],cz+(gz-cz)*j[2]
            if project then cx,cy,cz=k[1],k[2],k[3] end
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
            if ch.bend then
                local sx,sy,sz=direction(cx-px,cy-py,cz-pz,ux,uy,uz)
                basis[4],basis[5],basis[6],basis[7]=swing(ux,uy,uz,sx,sy,sz)
            end
        end
        k[7],k[8],k[9]=target[1],target[2],target[3]
        prev_target,previous=target,k
    end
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
function M.step(obj,poses,reset,bucket,intermediate)
    for _,p in ipairs(obj.profiles) do
        collider_points(p,poses)
        for n,ch in ipairs(p.def.chains) do
            if bucket and ch.shareKey then
                sharedIntegrate(p,n,poses,obj.overrides,reset,bucket,intermediate)
            else
                if p.history then p.history[n]=nil end
                integrate(ch,p.chains[n],p.cols,poses,obj.overrides,reset)
            end
        end
        if p.def.links then prepareLinks(p,poses) end
        if p.def.links or p.def.dynamic then
            for pass=1,16 do
                local residual=projectGroups(p,poses,obj.overrides)
                if residual<1e-6 then break end
                for n,ch in ipairs(p.def.chains) do integrate(ch,p.chains[n],p.cols,poses,obj.overrides,false,true) end
                if p.stripFeedback then stripFrames(p,poses,obj.overrides) end
            end
            stripFrames(p,poses,obj.overrides)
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
    local first=(def.contactSolver or def.poseVersion==2) and 1 or 2
    for _,ch in ipairs(def.chains) do
        for i=first,#ch.j do particles[ch.j[i][1][1]]=true end
    end
    local removed=0
    local function finite(x) return type(x)=="number" and x>-math.huge and x<math.huge end
    local function valid(link)
        if type(link)~="table" then return false end
        local a,b=def.chains[link[1]],def.chains[link[2]]
        if not a or not b or a==b or (link[5] and #a.j~=#b.j) then return false end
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
        assert(#b[3]==3 and #b[4]==4 and (not b[5] or def.rules[b[5]]),"invalid rest pose")
        known[b[1]]=true
    end
    assert(#def.localBones>0 and (#def.chains>0 or #def.rules>0),"empty profile")
    local owned={}
    local lostContacts=0
    for _,ch in ipairs(def.chains) do
        assert(#ch.j>=2 and #ch.force==3,"invalid chain")
        if ch.segment_start~=nil or ch.segment_count~=nil then
            local first,count=ch.segment_start or 1,ch.segment_count or 0
            assert(type(first)=="number" and first>=1 and first==math.floor(first),"invalid segment start")
            assert(type(count)=="number" and count>=0 and count==math.floor(count) and
                (count==0 or first+count<=#ch.j),"invalid segment count")
            if count>0 then def.contactSolver=true end
        end
        if ch.shareKey then
            assert(type(ch.shareKey)=="string" and #ch.shareKey==64 and type(ch.shareInputs)=="table" and #ch.shareInputs>0,"invalid shared chain")
            assert(not (def.nested or def.links or def.dynamic or ch.attach),"coupled shared chain")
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
            if index>1 or ch.root_swing then owned[j[1][1]]=true end
            if j[7]==nil then j[7]={} end
            local removed=usableColliders(j[7],def.cols)
            if removed>0 then ch.shareKey=nil;lostContacts=lostContacts+removed end
        end
    end
    for _,c in ipairs(def.cols) do assert(known[c[1]] and known[c[2]],"unknown collider node") end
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
        if row[3] or shape[1]~=shape[2] or shape[10]==2 or shape[11] then def.contactSolver=true end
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

local function tickBucket(scope,index)
    if scope then
        local bucket=scope[index]
        if not bucket then bucket={};scope[index]=bucket end
        return bucket
    end
end
local function step(s,dt,scope)
    local pose=sample(s)
    if #s.def.chains==0 then
        s.previous=pose
        writePose(s,pose,s.shown)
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
        s.sim=Solver.new({s.def})
        s.acc=0
        local over=Solver.step(s.sim,pose,true,tickBucket(scope,0))
        s.current=anchorLocal(s,pose,over,s.current)
        s.prior=nil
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
            local over=Solver.step(s.sim,input,false,tickBucket(scope,j),j<steps)
            s.lastFixed=input
            if j>=steps-1 then s.prior,s.current=s.current,anchorLocal(s,input,over,s.prior) end
        end
    end
    s.previous=pose
    writePose(s,pose,anchorWorld(s,pose,s.prior,s.current,s.acc/fixed))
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
    if not getParent or (not def.contactSolver and (def.dynamic or def.links or def.tailRecovery)) then return "garment" end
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
    for _,i in ipairs(def.tailRecovery or {}) do
        local n=def.chains[i].j[1][1][1]
        if localMounts[n] then sweepReaders[n]=true end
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
                local v=getParent(u,n)
                if type(v)~="number" or v < -1 or v>def.count or v~=math.floor(v) then return false end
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
local function bind(w,u,id,def)
    for _,check in ipairs(def.guards or {}) do
        if not U.has_node(u,check[2]) or U.node(u,check[2])~=check[1] then return end
    end
    if U.num_scene_graph_items and U.num_scene_graph_items(u)~=def.count then return end
    for _,b in ipairs(def.localBones) do
        if not U.has_node(u,b[6]) or U.node(u,b[6])~=b[1] then return end
    end
    local route
    if def.poseVersion==2 then
        local ok,value=pcall(v2Route,u,def)
        if ok then route=value else route="garment" end
    end
    if def.contactSolver or route=="garment" then
        local ok,result=pcall(function()
            bindContacts=bindContacts or require("mods/lc/ias_patch_physics/contact_runtime")
            return bindContacts(w,u,id,def,route)
        end)
        if ok then instances[u]=result else report(id,result) end
    else
        instances[u]=newPoseState(w,u,id,def,step,route)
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
    local scopes={}
    for u,s in pairs(instances) do
        if not live[s.w] or not U.alive(u) or hex(u)~=s.id then
            instances[u]=nil
            local record=bus.physicsUnits[u]
            if record and record.world==s.w and record.id==s.id then bus.physicsUnits[u]=nil end
        elseif not s.retryAt or clock>=s.retryAt then
            local rec=bus.physicsUnits[u]
            local scope
            if rec and rec.actor and s.def.shareable then
                local world=scopes[s.w] or {};scopes[s.w]=world
                scope=world[rec.actor] or {};world[rec.actor]=scope
            end
            local ok,e=pcall(s.step,s,dt,scope)
            if not ok then s.retryAt=clock+3;s.previous=nil;pcall(restore,s);report(s.id,e) end
        end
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
return {name="IAS 物理与幻化",version="0.3.7.20",author="lc",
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
    update(ctx,dt,frameWorlds)
 end,
 on_disable=function() if panel then pcall(panel.close);panel=nil end;stop() end}

end
local descriptor={name="\073\065\083\032\231\137\169\231\144\134\228\184\142\229\185\187\229\140\150",author="\108\099",version="\048\046\051\046\055\046\050\048"}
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
