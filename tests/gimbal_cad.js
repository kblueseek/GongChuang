const fs = require('node:fs');
const zlib = require('node:zlib');
const assert = require('node:assert/strict');
const P=require('../tools/gimbal/plan.js');
const boxes=P.defaults.boxes;
const fine=boxes.flatMap(P.leaves);
assert.equal(fine.length,466);
const source = fs.readFileSync(require.resolve('../tools/gimbal/cad.js'), 'utf8');
const parts = JSON.parse(source.trim().slice('const CAD='.length, -1));
const mounts = new Map();
let triangles = 0, vertices = 0;
for (const [group, color, n, data] of parts) {
  const raw = zlib.gunzipSync(Buffer.from(data,'base64'));
  if (group === 4 || (group === 0 && !mounts.has(color))) mounts.set(color, new Int16Array(raw.buffer, raw.byteOffset, n*3));
  triangles += (raw.length - 6*n)/12;
  vertices += n;
  const bounds = fine.filter(b => b[1]===group || (group===0 && b[1]===5));
  for(let i=0;i<n;i++){
    const x=raw.readInt16LE(i*6)/50, y=raw.readInt16LE(i*6+2)/50, z=raw.readInt16LE(i*6+4)/50;
    if(!bounds.some(b=>x>=b[2]&&x<=b[5]&&y>=b[3]&&y<=b[6]&&z>=b[4]&&z<=b[7]))
      assert.fail([group,color,x,y,z].join(' '));
  }
  // Check interiors as well as the vertices. Long faces may cross multiple cells.
  for(let i=6*n;i<raw.length;i+=12){
    const a=6*raw.readUInt32LE(i),b=6*raw.readUInt32LE(i+4),d=6*raw.readUInt32LE(i+8);
    const coord=k=>(raw.readInt16LE(a+k)+raw.readInt16LE(b+k)+raw.readInt16LE(d+k))/150;
    const x=coord(0),y=coord(2),z=coord(4);
    if(!bounds.some(box=>x>=box[2]&&x<=box[5]&&y>=box[3]&&y<=box[6]&&z>=box[4]&&z<=box[7]))
      assert.fail(['triangle centroid',group,color,x,y,z].join(' '));
  }
}
assert.equal(triangles,1670260);
console.log('PASS: CAD vertices inside default proxies',vertices,'triangles',triangles);

const {x,y,top,height}=P.payload;
const text=fs.readFileSync(require.resolve('../tools/gimbal/material.js'),'utf8');
const [, , count, encoded]=JSON.parse(text.trim().slice('const MATERIAL='.length,-1));
const buf=zlib.gunzipSync(Buffer.from(encoded,'base64'));
const layers=P.boxesFor({...P.defaults,holding:true}).slice(boxes.length).flatMap(P.leaves);
let minZ=Infinity,maxZ=-Infinity;
for(let i=0;i<count;i++){
  const u=x+buf.readInt16LE(i*6)/50,v=y+buf.readInt16LE(i*6+2)/50;
  const z=(top-height)+buf.readInt16LE(i*6+4)/50;
  minZ=Math.min(minZ,z);maxZ=Math.max(maxZ,z);
  assert(layers.some(b=>u>=b[2]&&u<=b[5]&&v>=b[3]&&v<=b[6]&&z>=b[4]&&z<=b[7]));
}
const fingers=mounts.get('dc603c');
let rim=-Infinity;
for(let i=0;i<fingers.length;i+=3){
  if(fingers[i]/50>230)rim=Math.max(rim,fingers[i+2]/50);
}
assert.equal(maxZ,rim);
assert.equal(maxZ-minZ,60);
console.log('PASS: material vertices covered, rim and top coplanar at',rim);


function bounds(color){
  const v=mounts.get(color),lo=[Infinity,Infinity,Infinity],hi=lo.map(x=>-x);
  for(let i=0;i<v.length;i++){
    const k=i%3;
    lo[k]=Math.min(lo[k],v[i]/50);
    hi[k]=Math.max(hi[k],v[i]/50);
  }
  return [...lo,...hi];
}
for(const [color,z,Z] of [['287888',55,59],['526ba0',0,5],['148b78',55,58],['456fab',2,5]]){
  const b=bounds(color);
  assert.equal(b[2],z);
  assert.equal(b[5],Z);
}
assert.equal(bounds('456fab')[3],-87);
assert.equal(bounds('526ba0')[0],-81);
const topPlate=mounts.get('287888');
let bore=0;
for(let i=0;i<topPlate.length;i+=3)
  if(topPlate[i+2]===59*50&&Math.abs(Math.hypot(topPlate[i],topPlate[i+1])/50-27.75)<.04)bore++;
assert(bore>=24);
const tray=mounts.get('d85838');
for(let i=0;i<tray.length;i+=3){
  const x=tray[i]/50,y=tray[i+1]/50,z=tray[i+2]/50;
  assert(boxes.some(b=>b[0].startsWith('物料转盘')&&x>=b[2]&&y>=b[3]&&z>=b[4]&&x<=b[5]&&y<=b[6]&&z<=b[7]));
}
console.log('PASS: 3B plate elevations, suspension gap, yaw bore and tray bounds');
const jawBoxes=boxes.flatMap(P.leaves).filter(b=>b[0].startsWith('夹指·'));
assert(jawBoxes.length>9);
const jawChunk=parts.find(([g,col])=>g===4&&col==='dc603c');
const jawData=zlib.gunzipSync(Buffer.from(jawChunk[3],'base64'));
const faces=new Uint32Array(jawData.buffer,jawData.byteOffset+6*jawChunk[2]);
for(let step=0;step<=32;step++){
  const theta=step*P.payload.close/32;
  const C=Math.cos(theta),S=Math.sin(theta);
  for(let k=0;k<faces.length;k++){
    const side=k<3576*3?1:-1;
    const ox=186.443+side*.087,oy=-2.093+side*11.25;
    const i=3*faces[k],dx=fingers[i]/50-ox,dy=fingers[i+1]/50-oy;
    const x=ox+C*dx+side*S*dy,y=oy+C*dy-side*S*dx,z=fingers[i+2]/50;
    assert(jawBoxes.some(b=>x>=b[2]&&y>=b[3]&&z>=b[4]&&x<=b[5]&&y<=b[6]&&z<=b[7]));
  }
}
console.log('PASS: segmented finger coverage at 33 jaw angles');
