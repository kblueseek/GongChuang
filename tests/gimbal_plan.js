const assert=require('node:assert/strict');
const P=require('../tools/gimbal/plan.js');
const c=P.validate(structuredClone(P.defaults)),zero=[0,0,0];
assert.deepEqual(c.pivot,[0,0]);
assert(P.test(c,zero,[60,0,0]).ok);
assert(!P.test(c,[701,0,0]).ok);
assert.throws(()=>P.validate({...c,version:1}));
assert.throws(()=>P.validate({...c,lift:[0,2,0]}));
assert.throws(()=>P.header(c));
assert.deepEqual(P.pose({...c,sign:-1,ext:[-500,60,-30]},[90,100,-100]),[c.angle-90,1,-18]);
const a=zero,b=[360,0,0];
assert(P.test(c,a).ok && P.test(c,b).ok && P.test(c,a,b).ok);
const obstacle=['test',0,-25,-240,100,25,-165,260];
assert(!P.test({...c,boxes:[...c.boxes,obstacle]},[30,0,0]).ok);
assert.throws(()=>P.validate({...c,holding:'false'}));
for(const holding of [false,true]){
  const cfg={...c,holding},m=P.move(cfg,[60,0,0],[60,-650,0]);
  assert(m.hit.pair.includes('物料转盘') && !m.hit.ok && P.test(cfg,m.q).ok);
  assert(Math.abs(m.q[1]+(holding?39:326.375))<.04);
}
// Loaded 3B, lift -15 mm and extension -30 mm, including the reported angle.
const loaded={...c,holding:true};
const result=P.move(loaded,[144.0422,0,0],b);
assert(result.hit.ok && result.q[0]===360);
assert(result.hit.gap>4.08 && result.hit.gap<4.1);
assert(P.test(loaded,a,b).ok);
assert(!P.test({...loaded,pivot:[0,-1]},a,b).ok);
assert(!P.test({...loaded,margin:4.5},a,b).ok);
const blocked={...loaded,boxes:[...c.boxes,obstacle]};
assert(P.test(blocked,a).ok && P.test(blocked,b).ok && !P.test(blocked,a,b).ok);
assert.throws(()=>P.validate({...c,version:5}));
assert.deepEqual(P.pose(c,[0,93.75,250]),[-121.04,0,0]);
const home={...c,sweep:process.argv.includes('--sweep'),brake:[2,15,20],holding:process.argv.includes('--holding')};
assert(P.header(home).includes('Includes the 2027 workpiece')===home.holding);
assert(P.boxesFor({...c,holding:true}).length===c.boxes.length+5);
if(process.argv[2] && !process.argv[2].startsWith('--')){
  const fs=require('fs'),path=require('path');
  fs.writeFileSync(path.join(process.argv[2],'GimbalGeometry.h'),P.header(home));
  const samples=[1,-1].map(d=>'144.0422 0 0 '+d+' 0 0 '+(home.sweep?0:1));
  for(let y=-180;y<=700;y+=13)for(let z=-875;z<155;z+=61)for(let x=-420;x<540;x+=97){
    const q=[y,z,x],d=[Math.sign(y%3),Math.sign(z%3),Math.sign(x%3)];
    const lo=q.map((v,i)=>v-home.brake[i]*(d[i]<0?2:1)),hi=q.map((v,i)=>v+home.brake[i]*(d[i]>0?2:1));
    samples.push([...q,...d,+P.test({...home,margin:home.margin+.01},lo,hi).ok].join(' '));
  }
  fs.writeFileSync(path.join(process.argv[2],'samples.txt'),samples.join('\n'));
}
console.log('PASS: swept yaw, coupled motion, travel bounds, calibration, obstacle');
const swept=P.boxesFor({...c,holding:true,sweep:true}).filter(b=>b[0].startsWith('空盘整圈'));
assert.equal(swept.length,9);
const fineSweep=swept.flatMap(P.leaves);
for(let i=0;i<3600;i++){
  const x=85.4+77.1*Math.cos(i*Math.PI/1800),y=-90+77.1*Math.sin(i*Math.PI/1800);
  assert(fineSweep.some(b=>x>=b[2]&&x<=b[5]&&y>=b[3]&&y<=b[6]));
}
assert(P.test({...c,sweep:true},zero).ok);
assert(!P.test({...c,sweep:true},zero,b).ok);
assert(P.header({...home,sweep:true}).includes('gc_detail'));
const oldJaw=['左右夹指',4,172.1,-27.6,179.6,251.1,23.3,201.7];
const legacy={...c,boxes:c.boxes.filter(b=>!b[0].startsWith('夹指·')).map(([n,...b])=>['旧 '+n,...b]).concat([oldJaw])};
const start=[100,0,200],lower=[100,-500,200];
assert(P.test(c,zero,start).ok && P.test(c,start,lower).ok);
assert(!P.test(legacy,start,lower).ok);
assert(P.test(c,start,[100,-750,200]).ok);
assert(!P.test(c,start,[100,-900,200]).ok);
// Cross-check the broad phase against an independent flat list of fine boxes.
// Renaming each leaf prevents the factory lookup from reapplying a subdivision.
for(const holding of [false,true])for(const sweep of [false,true]){
  const cfg={...c,holding,sweep};
  const flat=P.boxesFor(cfg).flatMap(P.leaves).map((b,i)=>['leaf '+i,...b.slice(1)]);
  const brute={...c,boxes:flat};
  for(let k=0;k<50;k++){
    const q=[-160+k*17,-(k*139%880),k*113%640-390];
    const goal=[q[0]+3,q[1]-25,q[2]+45];
    assert.equal(P.test(cfg,q,goal).ok,P.test(brute,q,goal).ok);
  }
}
const edit=c.boxes.find(b=>b[0]==='前轮组').slice();
assert(P.leaves(edit).length>1);
edit[5]+=1;
assert.deepEqual(P.leaves(edit),[edit]);
console.log('PASS: 200 flat vs hierarchical paths, custom obstacle fallback');
assert.throws(()=>P.header({...c,brake:[0,0,0]}),/停止行程/);
assert.throws(()=>P.header({...c,brake:[13,15,20]}),/12°/);
assert.throws(()=>P.header({...c,brake:[2,200,20]}),/行程边界/);
assert.throws(()=>P.header({...c,margin:0,brake:[2,15,20]}),/安全间隙/);
