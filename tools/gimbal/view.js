const $=id=>document.getElementById(id);
const groupNames=['车身','旋转架','升降','伸缩','夹爪','安装接触区'];
const colors=['#50647b','#3f607c','#149689','#ef9438','#dc603c','#8894a3'];
$('colors').innerHTML=groupNames.slice(0,5).map((s,i)=>'<span><i style="background:'+colors[i]+'"></i>'+s+'</span>').join('');
const model=(()=>{
  const T=THREE,scene=new T.Scene(),camera=new T.OrthographicCamera(-1,1,1,-1,.1,5000);
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true}),canvas=renderer.domElement;
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  $('view').append(canvas);
  camera.up.set(0,0,1);
  const sun=new T.DirectionalLight(0xffffff,2.1);
  sun.position.set(400,-500,900);
  scene.add(sun,new T.HemisphereLight(0xffffff,0xc0d0e0,1.85));
  const grid=new T.GridHelper(1200,48,0x8faabc,0xbdcdd8);
  grid.rotation.x=Math.PI/2;grid.position.z=-10.85;scene.add(grid);
  const groups=groupNames.map(()=>new T.Group());
  scene.add(groups[0],groups[1],groups[5]);groups[1].add(groups[2]);groups[2].add(groups[3]);groups[3].add(groups[4]);
  const loadGroup=new T.Group(),fingers=[];
  const {x,y,top,height,close}=Plan.payload;
  loadGroup.position.set(x,y,top-height);
  groups[4].add(loadGroup);
  let az,el,scale,center=new T.Vector3(),boxes=[],pending=false,angle=0,visible=false;
  function render(){
    if(pending)return;
    pending=true;
    requestAnimationFrame(()=>{pending=false;renderer.render(scene,camera)});
  }
  function orient(){
    const {clientWidth:w,clientHeight:h}=$('view'),k=scale/Math.max(1,Math.min(w,h))/2;
    Object.assign(camera,{left:-w*k,right:w*k,top:h*k,bottom:-h*k});
    camera.position.set(Math.cos(el)*Math.cos(az),Math.cos(el)*Math.sin(az),Math.sin(el)).multiplyScalar(1400).add(center);
    camera.lookAt(center);camera.updateProjectionMatrix();render();
  }
  // Plate inspection isolates the replacement parts visually. The collision
  // model remains in the full vehicle frame, including all accessories.
  const plateNames={'d85838':'tray','627991':'tray','287888':'upper','526ba0':'lower','148b78':'rearUpper','456fab':'rearLower',
    '288960':'bridge','62b989':'pins','bd7439':'brackets','c84a3b':'bolts','818f9e':'hubs',
    '344155':'motors','263449':'wheels','70849a':'rollers'};
  let inspection=null;
  const boards=new T.Group();
  scene.add(boards);
  function placeBoard(mesh){
    const n=mesh.name, main=n==='upper'||n==='lower';
    mesh.visible=!inspection||(inspection==='tray'&&(main||n==='tray'||n.startsWith('rear')))||inspection==='drive'||(inspection==='both'&&
      (main||n.startsWith('rear')||n==='bridge'||n==='pins'))||
      (inspection==='rear'&&n!=='upper'&&n!=='tray')||
      (inspection==='pair'&&main)||inspection===n||
      (inspection==='upper'&&n==='rearUpper')||(inspection==='lower'&&n==='rearLower');
    mesh.position.y=inspection==='pair'?(n==='upper'?142:-142):0;
  }
  function inspectPlates(which){
    inspection=which;
    const isolated=!!which;
    $('legend').hidden=isolated;
    $('boardInfo').hidden=!isolated;
    $('show').hidden=isolated;
    groups[0].visible=groups[1].visible=groups[5].visible=!isolated;
    boards.children.forEach(placeBoard);
    document.querySelectorAll('[data-plate]').forEach(b=>b.classList.toggle('primary',which===b.dataset.plate));
    if(!isolated){grid.visible=true;return;}
    const both=which==='both'||which==='drive';
    const pair=which==='pair';
    $('boardHint').textContent=pair?'车头朝上 · 左为上板，右为下板 · 仅显示时分开':
      both?'主板净距 50 mm · 仅隔离显示，仍按整车检测':'上方为车头 · 下方为独立后悬挂';
    if(which==='tray')$('boardHint').textContent='上方为车头 · 红色三孔盘装在前板中间，左侧大圆孔为云台轴心';
    if(which==='rear')$('boardHint').textContent='后下方看连接件 · 两组四孔 · 主板与悬挂间隙约 6 mm';
    if(which==='drive')$('boardHint').textContent='3B 实际装配 · 橙红色为物料转盘，绿色为后悬挂连接件 · 仍按整车检测';
    az=both ? .64 : which==='rear'?3.55:Math.PI;
    el=both ? .49 : which==='rear'?-.73:Math.PI/2-.0001;
    scale=which==='tray'?458:both?455:pair?600:which==='rear'?330:380;
    center.set(which==='tray'?24:which==='rear'?-96:pair?23.5:-9,-90,both||which==='rear'?30:which==='upper'?57:2.5);
    grid.visible=which!=='rear';
    orient();
  }
  document.querySelectorAll('[data-plate]').forEach(b=>b.onclick=()=>inspectPlates(b.dataset.plate));
  function preset(i){
    inspectPlates(i===5?'drive':null);
    if(i===5)return;
    if(i===6){
      groups[4].localToWorld(center.set(212,-2,200));
      az=angle+Math.PI/2;el=0;scale=130;
      if(!visible)$('show').click();
      orient();return;
    }
    if(i===4){
      groups[4].localToWorld(center.set(216,-2,loadGroup.visible?200:228));
      az=angle-1.04;el=.32;scale=198;orient();return;
    }
    az=[-.94,Math.PI,-Math.PI/2,angle-Math.PI/2][i];
    el=[.46,Math.PI/2-.0001,0,0][i];scale=i===1?485:585;
    center.set(0,-90,185);orient();
  }
  preset(0);
  new ResizeObserver(()=>{renderer.setSize($('view').clientWidth,$('view').clientHeight);orient()}).observe($('view'));
  document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>preset(+b.dataset.view));
  canvas.oncontextmenu=e=>e.preventDefault();
  canvas.onpointerdown=e=>canvas.setPointerCapture(e.pointerId);
  canvas.onpointermove=e=>{
    if(!canvas.hasPointerCapture(e.pointerId))return;
    if(e.buttons===2){
      const k=scale/Math.min(canvas.clientWidth,canvas.clientHeight);
      center.add(new T.Vector3(-e.movementX*k,e.movementY*k,0).applyQuaternion(camera.quaternion));
    }else{
      az-=e.movementX*.009;el=Math.max(-1.55,Math.min(1.57,el+e.movementY*.009));
    }orient();
  };
  canvas.onwheel=e=>{e.preventDefault();scale=Math.max(75,Math.min(1800,scale*Math.exp(.001*e.deltaY)));orient()};
  async function load(){
    for(const chunk of [...CAD,MATERIAL]){
      const [g,color,n,data]=chunk;
      const stream=new Blob([Uint8Array.from(atob(data),s=>s.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('gzip'));
      const raw=await new Response(stream).arrayBuffer(),geo=new T.BufferGeometry();
      geo.setAttribute('position',new T.BufferAttribute(Float32Array.from(new Int16Array(raw,0,n*3),x=>x/50),3));
      geo.setIndex(new T.BufferAttribute(new Uint32Array(raw.slice(n*6)),1));
      geo.computeVertexNormals();
      const mesh=new T.Mesh(geo,new T.MeshStandardMaterial({color:'#'+color,roughness:.63,metalness:.18,side:T.DoubleSide,flatShading:true}));
      if(g===0){
        mesh.name=plateNames[color]||'body';
        placeBoard(mesh);
        boards.add(mesh);
      }else if(chunk===MATERIAL){
        loadGroup.add(mesh);
      }else if(g===4&&color==='dc603c'){
        // build3b.py packs the two solids consecutively, right then left.
        for(const side of [1,-1]){
          const part=geo.clone();
          part.setDrawRange(side===1?0:3576*3,(side===1?3576:3226)*3);
          const joint=new T.Group(),finger=new T.Mesh(part,mesh.material);
          joint.position.set(186.443+side*.087,-2.093+side*11.25,0);
          finger.position.copy(joint.position).negate();
          joint.userData.cad=true; joint.visible=!$('hide').checked;
          joint.rotation.z=loadGroup.visible?-side*close:0;
          joint.add(finger);groups[4].add(joint);fingers.push({joint,side});
        }
        geo.dispose();
      }else{
        mesh.userData.cad=true;mesh.visible=g!==4||!$('hide').checked;
        groups[g].add(mesh);
      }
      render();
    }
    $('loading').hidden=true;
  }
  load().catch(err=>{$('loading').textContent='模型加载失败 '+err.message;console.error(err)});
  const cube=new T.BoxGeometry(),edges=new T.EdgesGeometry(cube);
  function rebuild(c){
    boxes.forEach(o=>{o.removeFromParent();o.material.dispose();o.children[0].material.dispose()});
    const parents=Plan.boxesFor(c);
    boxes=parents.flatMap((parent,id)=>Plan.leaves(parent).map(([,g,x,y,z,X,Y,Z],part)=>{
      const o=new T.Mesh(cube,new T.MeshBasicMaterial({transparent:true,opacity:.13,depthWrite:false}));
      o.add(new T.LineSegments(edges,new T.LineBasicMaterial()));
      o.position.set((x+X)/2,(y+Y)/2,(z+Z)/2);o.scale.set(X-x,Y-y,Z-z);
      o.userData={id,part};groups[g].add(o);return o;
    }));
    $('detailCount').textContent=parents.length+' 个初筛盒 · '+boxes.length+' 个精查盒';
  }
  function draw(c,q,hit,selected){
    const [a,h,e]=Plan.pose(c,q);
    angle=a*Math.PI/180;groups[1].rotation.z=angle;groups[1].position.set(...c.pivot,0);
    groups[2].position.z=h;groups[3].position.x=e;
    loadGroup.visible=!!c.holding;
    fingers.forEach(({joint,side})=>joint.rotation.z=c.holding?-side*close:0);
    const activeBoxes=Plan.boxesFor(c);
    groups[4].children.filter(o=>o.userData.cad).forEach(o=>o.visible=!$('hide').checked);
    boxes.forEach(o=>{
      const {id:i,part}=o.userData,k=hit.ids?.indexOf(i);
      const g=activeBoxes[i][1],bad=!hit.ok&&k>=0&&(!hit.sub?.length||hit.sub[k]===part),active=selected===i;
      o.visible=visible||bad||active||(g===4&&$('hide').checked);
      const col=bad?'#ff1339':active?'#086eff':i>=c.boxes.length?'#ba8700':colors[g];
      o.material.color.set(col);o.children[0].material.color.set(col);
      o.material.opacity=(active||bad) ? .38 : .12;
    });render();
  }
  return {draw,rebuild,toggle(){visible=!visible;$('show').textContent=visible?'隐藏包围盒':'包围盒'}};
})();

