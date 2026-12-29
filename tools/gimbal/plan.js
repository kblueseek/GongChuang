/* Coordinates in mm. Box = [name, group, xmin,ymin,zmin,xmax,ymax,zmax].
   0 fixed, 1 yaw, 2 lift, 3 extension, 4 tool, 5 fixed mounting interface. */
const Plan = (() => {
  const defaults = {
    version:6, sweep:false, holding:false, angle:-121.04, sign:1, pivot:[0,0], margin:4,
    // Motor delta, measured travel, physical offset of startup from CAD.
    lift:[1000,160,-15], ext:[500,60,-30],
    limits:[[-182,700],[-990,575],[-420,678]],
    travel:[[-165,0],[-105,35]], brake:[0,0,0],
    boxes:[
      ["夹爪连接块", 4, 164.7, 31.4, 249.0, 208.8, 39.9, 269.1],
      ["夹爪固定板", 4, 170.3, -19.2, 257.0, 263.1, 39.8, 261.1],
      ["前轮组", 0, 66.1, -218.5, -8.9, 149.9, 38.5, 68.9],
      ["后轮组", 0, -149.9, -218.5, -10.7, -66.1, 38.5, 68.9],
      ["侧板电子件", 0, -48.5, -217.4, 82.9, 47.6, -160.5, 99.3],
      ["下板", 0, -81.1, -216.1, 0.0, 128.0, 38.1, 5.0],
      ["上板", 5, -80.8, -216.1, 54.9, 128.0, 38.1, 59.1],
      ["夹指·齿轮", 4, 173, -26.2, 197.6, 193, 21.9, 201.7],
      ["夹指·斜臂 1", 4, 193, -24.1, 197.0, 196, 19.8, 201.7],
      ["夹指·斜臂 2", 4, 196, -24.1, 194.0, 199, 19.7, 201.7],
      ["夹指·斜臂 3", 4, 199, -24.0, 189.9, 202, 19.7, 201.7],
      ["夹指·斜臂 4", 4, 202, -24.0, 188.7, 204, 19.6, 199.9],
      ["夹指·斜臂 5", 4, 204, -24.0, 188.6, 206.1, 19.5, 197.0],
      ["夹指·圆环根部", 4, 206.1, -24.0, 179.6, 215, 19.5, 194.9],
      ["夹指·圆环中段", 4, 215, -23.8, 179.6, 241, 19.2, 193.7],
      ["夹指·圆环前端", 4, 241, -19.6, 179.6, 250, 14.8, 193.7],
      ["底盘附件", 0, -55.8, -211.6, -10.7, 59.9, 33.6, 55.0],
      ["横向导轨", 3, -83.6, 34.6, 249.0, 216.5, 45.8, 285.6],
      ["夹爪舵机", 4, 173.8, -23.5, 201.6, 199.0, 20.2, 257.1],
      ["悬挂上板", 0, -146.1, -167.3, 54.9, -87.0, -13.2, 58.0],
      ["悬挂下板", 0, -129.1, -167.0, 1.9, -87.0, -12.9, 5.0],
      ["物料转盘1", 0, 8, -118.0, 99.4, 22, -62.7, 108.5],
      ["物料转盘2", 0, 22, -125.2, 99.4, 40, -55.6, 108.5],
      ["物料转盘3", 0, 40, -131.9, 99.4, 58, -48.2, 108.5],
      ["物料转盘4", 0, 58, -146.1, 99.4, 78, -32.6, 108.5],
      ["物料转盘5", 0, 78, -161.2, 99.4, 142, -18.4, 108.5],
      ["顶部支架", 1, -22.1, -32.2, 378.7, 167.0, 12.2, 381.8],
      ["中央电路板", 0, -78.7, -126.1, 87.9, -6.5, -59.0, 110.7],
      ["中央电路板边缘", 0, -6.5, -126.1, 87.9, -4.6, -59.25, 110.7],
      ["悬挂连接件", 0, -128.8, -110.0, 4.9, -41.3, -69.9, 31.0],
      ["转盘舵机", 0, 68.1, -100.1, 52.0, 122.6, -80.0, 99.5],
      ["升降滑台", 2, -43.5, -50.5, 262.2, 88.2, 41.3, 324.6],
      ["旋转底架", 1, -37.8, -37.8, 62.5, 37.8, 37.8, 118.1],
      ["顶架", 1, -37.4, -41.1, 330.2, 37.7, 32.3, 378.8],
      ["立柱", 1, -33.4, -38.6, 75.0, 33.7, 22.2, 375.0],
      ["云台轴承座", 5, -36.0, -36.0, 54.0, 36.0, 36.0, 65.3],
      ["升降驱动", 1, -28.8, -38.2, 74.6, 19.1, 24.1, 116.7],
      ["配重", 3, -82.5, 45.4, 257.0, -44.3, 70.8, 269.1],
      ["驱动尾部", 1, -23.4, -49.2, 74.6, 18.7, -36.6, 119.4],
      ["电机接头", 1, -26.5, -48.5, 89.3, -18.7, -39.5, 101.9]
    ]
  };
  // The jaw rim is 8 mm below the gear top. All coordinates are in
  // the tool's CAD frame, prior to telescoping, lift and yaw.
  const payload={x:228.064,y:-2.404,top:193.68,height:60,close:.0166};
  const bottom=payload.top-payload.height;
  const materialBoxes=[[0,19,25],[19,30,22.5],[30,41,20],[41,52,17.5],[52,60,15]]
    .map(([lo,hi,r])=>{
      const d=r+.02; // include mesh quantization
      return ['2027 物料',4,payload.x-d,payload.y-d,bottom+lo,payload.x+d,payload.y+d,bottom+hi];
    });
  // Optional conservative envelope for a full turn of the empty 3B tray.
  const sweepEdges=[8.2,16,21,25,29,33,38,44,52,162.6];
  const swept=sweepEdges.slice(1).map((end,i)=>{
    const r=Math.ceil(Math.sqrt(77.2**2-Math.max(0,85.4-end)**2)*10)/10;
    return ['空盘整圈扫掠 '+(i+1),0,sweepEdges[i],-90-r,99.4,end,-90+r,108.5];
  });
  function boxesFor(c){
    // Only substitute the untouched CAD tray boxes. Retain edited obstacles and indices.
    let fixed=c.boxes;
    if(c.sweep){
      let n=0;
      fixed=c.boxes.map(b=>n<swept.length&&defaults.boxes.some(d=>
        d[0].startsWith('物料转盘')&&d.every((v,i)=>v===b[i]))?swept[n++]:b);
      fixed.push(...swept.slice(n));
    }
    return c.holding?fixed.concat(materialBoxes):fixed;
  }
  // Use CAD details only for exact factory parents. A custom box always
  // protects its entire volume. Imported JSON cannot supply unchecked leaves.
  const data=typeof module!=='undefined'?require('./detail.js'):CAD_DETAIL;
  const detail=new Map();
  function register(parent,leaves){
    if(!leaves.length||leaves.some(b=>b.some((v,k)=>!Number.isFinite(v)||
        (k<3?(v<parent[k+2]||v>=b[k+3]):v>parent[k+2]))))throw Error('细分几何超出部件范围');
    detail.set(parent[0]+"/"+parent[4],{parent,leaves:leaves.map(b=>[parent[0],parent[1],...b])});
  }
  for(const [parent,leaves] of data)register(parent,leaves);
  // Circumscribe each payload layer and each swept tray strip with slices.
  function roundSlices(box,cx,cy,r,n){
    const [,,x,y,z,X,Y,Z]=box,leaves=[];
    for(let i=0;i<n;i++){
      const l=x+(X-x)*i/n,h=i===n-1?X:x+(X-x)*(i+1)/n;
      const dx=Math.max(0,l-cx,cx-h);
      const d=Math.sqrt(Math.max(0,r*r-dx*dx))+.001;
      leaves.push([l,Math.max(y,cy-d),z,h,Math.min(Y,cy+d),Z]);
    }
    register(box,leaves);
  }
  for(const b of materialBoxes)roundSlices(b,payload.x,payload.y,b[5]-payload.x,9);
  for(const b of swept)roundSlices(b,85.4,-90,77.2,b===swept.at(-1)?14:4);
  function leaves(b){
    const entry=detail.get(b[0]+"/"+b[4]);
    return entry&&entry.parent.every((v,i)=>v===b[i])?entry.leaves:[b];
  }
  const rad=Math.PI/180;
  function validate(c){
    const nums=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(x=>Number.isFinite(x)&&Math.abs(x)<=1e5);
    const ranges=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(v=>nums(v,2)&&v[0]<v[1]);
    if(c.version!==6||(c.sweep!==undefined&&typeof c.sweep!=='boolean')||(c.holding!==undefined&&typeof c.holding!=="boolean")||!nums([c.angle,c.margin],2)||c.margin<0||![1,-1].includes(c.sign)||
       !nums(c.pivot,2)||!nums(c.brake,3)||c.brake.some(x=>x<0)||
       ![c.ext,c.lift].every(v=>nums(v,3)&&v[0]&&v[1])||
       !ranges(c.travel,2)||!ranges(c.limits,3)||c.limits[0][1]-c.limits[0][0]>3600||
       !Array.isArray(c.boxes)||c.boxes.length>100||!c.boxes.every(([name,g,...b])=>
         typeof name==='string'&&Number.isInteger(g)&&g>=0&&g<=5&&nums(b,6)&&b.slice(0,3).every((x,i)=>x<b[i+3]))||
       ![0,1,2,3,4].every(g=>c.boxes.some(b=>b[1]===g)))throw Error('请检查标定、限位和各组包围盒的数值与顺序');
    const bounds=limits(c);
    if(bounds.some(([a,b])=>a>b||a>0||b<0))throw Error('上电零位超出有效行程');
    return c;
  }
  function limits(c){
    return c.limits.map(([lo,hi],i)=>{
      if(!i)return [lo,hi];
      const [d,m,o]=i===1?c.lift:c.ext;
      const ends=c.travel[i-1].map(x=>(x-o)*d/m);
      return [Math.max(lo,Math.min(...ends)),Math.min(hi,Math.max(...ends))];
    });
  }
  function pose(c,q){
    return [c.angle+c.sign*q[0],c.lift[2]+q[1]*c.lift[1]/c.lift[0],c.ext[2]+q[2]*c.ext[1]/c.ext[0]];
  }
  // SAT on four horizontal axes plus Z. A positive maximum gap is a
  // lower bound on distance. Treat the entire independent axis interval
  // as occupied, including asynchronous lift and extension.
  function test(c,a,b=a){
    if(![a,b].every(q=>q.length===3&&q.every(Number.isFinite)))throw Error('坐标无效');
    const bounds=limits(c);
    if(bounds.some(([l,h],i)=>Math.min(a[i],b[i])<l-1e-7||Math.max(a[i],b[i])>h+1e-7))
      return {gap:-Infinity,pair:'行程边界',ok:false};
    const p=pose(c,a),q=pose(c,b), dh=Math.abs(p[1]-q[1])/2,de=Math.abs(p[2]-q[2])/2;
    const h=(p[1]+q[1])/2,e=(p[2]+q[2])/2;
    const n=Math.max(1,Math.ceil(Math.abs(q[0]-p[0]))), da=(q[0]-p[0])*rad/n;
    let gap=Infinity,pair='',ids=[],sub=[];
    const source=boxesFor(c);
    function prepare([name,g,x,y,z,X,Y,Z],id,index){
      const u=(x+X)/2+(g===3||g===4?e:0),v=(y+Y)/2;
      const w=(X-x)/2+(g===3||g===4?de:0),d=(Y-y)/2;
      const radius=Math.hypot(Math.abs(u)+w,Math.abs(v)+d);
      const inner=g===0?Math.hypot(Math.max(0,Math.abs(u-c.pivot[0])-w),
                                  Math.max(0,Math.abs(v-c.pivot[1])-d)):0;
      return {name,g,id,index,u,v,w,d,outer:radius,inner,z:(z+Z)/2+(g>=2&&g<=4?h:0),
        t:(Z-z)/2+(g>=2&&g<=4?dh:0),pad:radius*Math.abs(da)/2,children:null};
    }
    const boxes=source.map((box,id)=>prepare(box,id,-1));
    const fixed=boxes.filter(t=>t.g===0||t.g===5),moving=boxes.filter(t=>t.g>0&&t.g<5);
    function children(x){
      if(!x.children)x.children=leaves(source[x.id]).map((box,k)=>prepare(box,x.id,k));
      return x.children;
    }
    let C,S,A,B;
    function distance(x,y,local){
      if(local)return Math.max(Math.abs(x.u-y.u)-x.w-y.w,Math.abs(x.v-y.v)-x.d-y.d,
        Math.abs(x.z-y.z)-x.t-y.t+(y.g===2?2*dh:0));
      const z=Math.abs(x.z-y.z)-x.t-y.t;
      if(z>=gap)return z;
      const dx=c.pivot[0]+C*x.u-S*x.v-y.u,dy=c.pivot[1]+S*x.u+C*x.v-y.v;
      return Math.max(z,x.g===1?y.inner-x.outer:-Infinity,Math.max(Math.abs(dx)-y.w-A*x.w-B*x.d,
        Math.abs(dy)-y.d-B*x.w-A*x.d,Math.abs(C*dx+S*dy)-x.w-A*y.w-B*y.d,
        Math.abs(C*dy-S*dx)-x.d-B*y.w-A*y.d)-x.pad);
    }
    function compare(x,y,local){
      const coarse=distance(x,y,local);
      if(coarse>=gap)return;
      // A separated parent certifies the whole interval. Refine only close pairs.
      if(coarse>c.margin && n>1){
        gap=coarse;pair=x.name+' / '+y.name;ids=[x.id,y.id];sub=[];return;
      }
      const ys=children(y);
      for(const u of children(x)){
        if(distance(u,y,local)>=gap)continue;
        for(const v of ys){
          const d=distance(u,v,local);
          if(d<gap){gap=d;pair=x.name+' / '+y.name;ids=[x.id,y.id];sub=[u.index,v.index]}
        }
      }
    }
    for(const x of moving)if(x.g===4)for(const y of moving)
      if(y.g===1||y.g===2)compare(x,y,true);
    for(let j=0;j<n;j++){
      const theta=p[0]*rad+(j+.5)*da;
      C=Math.cos(theta);S=Math.sin(theta);A=Math.abs(C);B=Math.abs(S);
      for(const x of moving)for(const y of fixed){
        if(x.g===1&&y.g===5)continue;
        if(Math.abs(x.z-y.z)-x.t-y.t<gap)compare(x,y,false);
      }
    }
    return {gap,pair,ids,sub,ok:gap>c.margin};
  }
  function move(c,a,b){
    const hit=test(c,a,b);
    if(hit.ok)return {q:b,hit};
    let l=0,r=1;
    const at=t=>a.map((x,i)=>x+t*(b[i]-x));
    for(let j=0;j<15;j++){
      const m=(l+r)/2;
      if(test(c,a,at(m)).ok)l=m;else r=m;
    }
    return {q:at(l),hit:test(c,a,at(r))};
  }
  function header(c){
    validate(c);
    if(boxesFor(c).length>49)throw Error('当前有 '+boxesFor(c).length+' 个初筛盒，固件上限为 49 个。');
    if(c.brake.some(x=>x<=0)||c.brake[0]>12)throw Error('三轴停止行程均须大于 0，Yaw 不得超过 12°。');
    if(c.margin<=0)throw Error('请在「零点标定」中设置大于 0 的安全间隙并应用。');
    const stop=test({...c,margin:c.margin+.01},c.brake.map(x=>-x),c.brake);
    if(!stop.ok)throw Error('上电位预留停止行程后受阻，涉及'+stop.pair+'。请核对机械零位、行程和实测停止距离。');
    const f=x=>x.toExponential(9)+'f';
    const arr=a=>'{'+a.map(f).join(', ')+'}';
    const lines=['/* Generated by tools/gimbal. Verify on the actual robot before use. */',
      c.sweep?'/* Empty tray full sweep */':'/* 3B tray fixed at CAD angle only */',
      c.holding?'/* Includes the 2027 workpiece for all poses. */':'/* Empty tool only. No workpiece protection. */',
      '#pragma once','static const float gc_zero[3] = '+arr(pose(c,[0,0,0]))+';',
      'static const float gc_scale[3] = '+arr([c.sign,c.lift[1]/c.lift[0],c.ext[1]/c.ext[0]])+';',
      'static const float gc_pivot[2] = '+arr(c.pivot)+';',
      'static const float gc_margin = '+f(c.margin)+';',
      'static const float gc_stop[3] = '+arr(c.brake)+';',
      'static const float gc_limits[3][2] = {'+limits(c).map(arr).join(', ')+'};',
      '#define GC_STEPS '+Math.ceil(2*c.brake[0]),
      '#define GC_MOVING_STEPS '+Math.ceil(3*c.brake[0]),
      'static const GuardBox gc_boxes[] = {'];
    const parents=boxesFor(c),fine=parents.map(leaves),flat=fine.flat();
    if(flat.length>1024)throw Error('细分盒超过 1024 个，请核对重复部件。');
    function row([,g,x,y,z,X,Y,Z]){
      const dimensions=[(x+X)/2,(y+Y)/2,(z+Z)/2,(X-x)/2,(Y-y)/2,(Z-z)/2];
      return '    {'+g+', '+dimensions.map(f).join(', ')+'},';
    }
    const offsets=[0];
    for(const list of fine)offsets.push(offsets.at(-1)+list.length);
    lines.push(...parents.map(row),'};','#define GC_DETAIL_VERSION 1',
      'static const unsigned short gc_offset[] = {'+offsets.join(',')+'};',
      'static const GuardBox gc_detail[] = {',...flat.map(row));
    return lines.concat('};','').join('\n');
  }
  return {defaults,payload,boxesFor,leaves,validate,limits,pose,test,move,header};
})();
if(typeof module!=='undefined')module.exports=Plan;


