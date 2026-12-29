let cfg=structuredClone(Plan.defaults),q=[0,0,0],tab=0;
const fields=arr=>arr.map(x=>'<input type="number" step="any" value="'+x+'">').join('');
const values=el=>Array.from(el.querySelectorAll('input[type=number]'),i=>i.valueAsNumber);
const fmt=x=>Number(x.toFixed(4));
const axes=['Yaw 旋转','升降','伸缩'];
function attempt(fn){try{$('msg').textContent='';fn()}catch(e){$('msg').textContent=e.message}}
function refresh(reason){
  clearExport();
  $("msg").textContent="";
  const check=Plan.test(cfg,q),p=Plan.pose(cfg,q),bounds=Plan.limits(cfg);
  $('status').classList.toggle('bad',!check.ok||!!reason);
  $('state').textContent=!check.ok?'当前姿态越界':reason?'已拦截运动':'模型内可行';
  $('gap').textContent=Number.isFinite(check.gap)?check.gap.toFixed(1)+' mm':'—';
  $('pair').textContent=(reason?'路径受阻 · '+reason:'当前最近 · '+check.pair);
  $('holding').checked=!!cfg.holding;
  $('sweep').checked=!!cfg.sweep;
  $('payloadStatus').textContent=cfg.holding?'物料离地约 '+(Plan.payload.top-Plan.payload.height+p[1]+10.686).toFixed(1)+' mm':'空爪';
  model.draw(cfg,q,check,tab===2?$('list').selectedIndex:-1);
  axes.forEach((_,i)=>{
    $('v'+i).value=fmt(q[i]);$('r'+i).value=q[i];$('d'+i).textContent=p[i].toFixed(1)+(i?' mm':'°');
    $('target').children[i].value=fmt(q[i]);
  });
  const [lo,hi]=bounds[0];
  $('min').textContent=lo+'°';$('max').textContent=hi+'°';
  let html='';
  for(let i=0;i<120;i++){
    const a=lo+(hi-lo)*i/120,b=lo+(hi-lo)*(i+1)/120;
    const h=Plan.test(cfg,[a,q[1],q[2]],[b,q[1],q[2]]);
    html+='<i title="'+fmt(a)+'° ~ '+fmt(b)+'°" style="background:'+(q[0]>=a&&q[0]<b?'#152c47':h.ok?'#29ae98':'#ed735d')+'"></i>';
  }
  $('chart').innerHTML=html;
}
function move(target){
  attempt(()=>{
    if(!target.every(Number.isFinite))throw Error('请输入有效角度');
    if($('lock').checked){
      if(!Plan.test(cfg,q).ok)throw Error('当前已越界，请先解除离线拦截并移回可行姿态。');
      const m=Plan.move(cfg,q,target);q=m.q;refresh(m.hit.ok?'':m.hit.pair);
    }else{
      q=target.map((x,i)=>Math.min(Plan.limits(cfg)[i][1],Math.max(Plan.limits(cfg)[i][0],x)));refresh();
    }
  });
}
function editor(){
  const [name,g,...b]=cfg.boxes[$('list').selectedIndex];
  $('editor').innerHTML='<p>名称与所属部件 · '+Plan.leaves(cfg.boxes[$('list').selectedIndex]).length+' 个检测盒</p><div class="field"><input id="name"><select id="group">'+groupNames.map(t=>'<option>'+t+'</option>').join('')+'</select></div><small>最小 X / Y / Z（mm）</small><div class="field">'+fields(b.slice(0,3))+'</div><small>最大 X / Y / Z（mm）</small><div class="field">'+fields(b.slice(3))+'</div>';
  $('name').value=name;$('group').selectedIndex=g;
}
function rebuild(next,index=0,home=false){
  cfg=Plan.validate(next);
  if(home)q=[0,0,0];
  $('axes').innerHTML='';
  $('target').innerHTML=fields(q);
  Plan.limits(cfg).forEach(([l,h],i)=>{
    $('axes').insertAdjacentHTML('beforeend','<div class="axis"><div class="row"><b>'+axes[i]+'</b><span><input id="v'+i+'" type="number" step="any"> °</span></div><input type="range" id="r'+i+'" min="'+l+'" max="'+h+'" step="any"><div class="row"><small>'+fmt(l)+'°</small><b id="d'+i+'"></b><small>'+fmt(h)+'°</small></div></div>');
    for(const id of ['v','r']){
      const el=$(id+i);el[id==='r'?'oninput':'onchange']=()=>move(q.map((x,j)=>j===i?el.valueAsNumber:x));
    }
  });
  $('list').replaceChildren(...cfg.boxes.map(([s,g])=>new Option(groupNames[g]+' · '+s)));
  $('list').selectedIndex=index;editor();model.rebuild(cfg);
  $('brake').innerHTML=cfg.brake.map((v,i)=>'<label>'+['Yaw','升降','伸缩'][i]+' (°)'+fields([v])+'</label>').join('');
  const row=(label,a)=>'<small>'+label+'</small><div class="field">'+fields(a)+'</div>';
  $('cal').innerHTML='<h3>固定上电位 → 模型位姿</h3><p>编码器相对上电位读数。沿臂伸出、向上为正。用两个位置的带符号差值标定，第三列为上电位置相对原装配的位移。</p>'+
    row('Yaw 零位角 ° / 方向 ±1 / 间隙 mm',[cfg.angle,cfg.sign,cfg.margin])+row('旋转中心相对 CAD 的 X / Y 偏移 mm',cfg.pivot)+
    row('升降　Δ电机 ° / Δ高度 mm / 上电偏移 mm',cfg.lift)+row('伸缩　Δ电机 ° / Δ长度 mm / 上电偏移 mm',cfg.ext)+
    '<h3>硬行程与电机限位</h3>'+cfg.travel.map((v,i)=>row(axes[i+1]+'相对 CAD 的最小 / 最大 mm',v)).join('')+
    cfg.limits.map((v,i)=>row(axes[i]+' 最小 / 最大 °',v)).join('')+
    '<button class="primary" id="calibrate">应用并回到上电位</button><p>当前换算　升降 '+(cfg.lift[1]/cfg.lift[0]).toFixed(5)+' · 伸缩 '+(cfg.ext[1]/cfg.ext[0]).toFixed(5)+' mm/°</p>';
  $('calibrate').onclick=()=>attempt(()=>{
    const [[angle,sign,margin],pivot,lift,ext,t1,t2,...limits]=Array.from($('cal').querySelectorAll('.field'),values);
    rebuild({...cfg,angle,sign,margin,pivot,lift,ext,travel:[t1,t2],limits},0,true);
  });
  refresh();
}
document.querySelectorAll('nav button').forEach((b,i)=>b.onclick=()=>{
  tab=i;document.querySelectorAll('section').forEach((s,j)=>s.hidden=j!==i);
  document.querySelectorAll('nav button').forEach((x,j)=>x.classList.toggle('active',i===j));refresh();
});
$('list').onchange=()=>{editor();refresh()};
$('show').onclick=()=>{model.toggle();refresh()};
$('hide').onchange=()=>refresh();
$('sweep').onchange=()=>{cfg.sweep=$('sweep').checked;model.rebuild(cfg);refresh()};
$('holding').onchange=()=>{
  cfg.holding=$('holding').checked;
  model.rebuild(cfg);
  refresh();
  if(cfg.holding&&!Plan.test(cfg,q).ok)$('msg').textContent='当前姿态无法容纳物料。先关闭夹持，再调整高度或方向。';
};
$('lock').onchange=()=>refresh();
$('zero').onclick=()=>move([0,0,0]);
$('cad').onclick=()=>move([(-121.04-cfg.angle)/cfg.sign,...[cfg.lift,cfg.ext].map(([d,m,o])=>-o*d/m)]);
$('go').onclick=()=>move(values($('target')));
$('reset').onclick=()=>{if(confirm('放弃当前配置并恢复示例？'))rebuild(structuredClone(Plan.defaults),0,true)};
for(const action of ['apply','add','remove'])$(action).onclick=()=>attempt(()=>{
  const c=structuredClone(cfg),b=c.boxes;let i=$('list').selectedIndex;
  if(action==='add'){i=b.length;b.push(['新增障碍物',0,120,30,90,160,80,180])}
  else if(action==='remove'){b.splice(i,1);i=Math.max(0,i-1)}
  else b[i]=[$('name').value,$('group').selectedIndex,...values($('editor'))];
  rebuild(c,i);
});
function download(name,data){
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([data],{type:'application/octet-stream'}));
  a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
}
$('brake').onchange=()=>attempt(()=>{cfg=Plan.validate({...cfg,brake:values($('brake'))})});
$('save').onclick=()=>attempt(()=>download('gimbal-3B-v6.json',JSON.stringify(Plan.validate({...cfg,brake:values($('brake'))}),null,2)));
$('load').onclick=()=>$('file').click();
$('file').onchange=async()=>{
  const f=$('file').files[0];if(!f)return;
  const raw=await f.text();$('file').value='';attempt(()=>{
    const imported=JSON.parse(raw);
    if(imported.version!==6)throw Error('3B 的坐标和安装基准已改变，旧方案无法直接套用。请在 3B 中重新标定。');
    // Migrate only the original 3B cable box, preserving custom edits.
    const cable=['电机接线',1,-44.3,-48.5,89.3,-18.7,-31.2,101.9];
    const i=imported.boxes.findIndex(b=>cable.every((v,j)=>b[j]===v));
    if(i>=0)imported.boxes[i]=structuredClone(Plan.defaults.boxes.find(b=>b[0]==='电机接头'));
    const oldJaw=['左右夹指',4,172.1,-27.6,179.6,251.1,23.3,201.7];
    const j=imported.boxes.findIndex(b=>oldJaw.every((v,k)=>b[k]===v));
    if(j>=0)imported.boxes.splice(j,1,...structuredClone(Plan.defaults.boxes.filter(b=>b[0].startsWith('夹指·'))));
    const board=['中央电路板',0,-78.7,-126.1,87.9,-4.6,-59,110.7];
    const k=imported.boxes.findIndex(b=>board.every((v,n)=>b[n]===v));
    if(k>=0)imported.boxes.splice(k,1,...structuredClone(Plan.defaults.boxes.filter(b=>b[0].startsWith('中央电路板'))));
    rebuild(imported,0,true);
    $('msg').textContent=(i>=0?'已更新电机接头，请核对走线。':'')+
      (k>=0?'已细分中央电路板圆角。':'')+(j>=0?'原夹指盒已按 3B 轮廓拆分，请复核夹持范围。':'');
  });
};
const exportStatus=$('exportStatus');
let headerURL;
function clearExport(){
  if(headerURL){URL.revokeObjectURL(headerURL);headerURL=null}
  exportStatus.replaceChildren();
  exportStatus.className='';
  $('brake').querySelectorAll('[aria-invalid]').forEach(el=>el.removeAttribute('aria-invalid'));
}
$('brake').oninput=clearExport;
function exportNotice(text,ready=false){
  exportStatus.textContent=text;
  exportStatus.classList.toggle('ready',ready);
  exportStatus.scrollIntoView({block:'nearest'});
}
$('export').onclick=()=>{
  clearExport();
  const inputs=Array.from($('brake').querySelectorAll('input'));
  const brake=values($('brake'));
  const errors=[];
  brake.forEach((v,i)=>{
    if(!Number.isFinite(v)||v<=0||(!i&&v>12)){
      inputs[i].setAttribute('aria-invalid','true');
      errors.push(!i&&v>12?'Yaw 停止行程超过 12°，请核对实测值，不能直接截小。':
        ['Yaw','升降','伸缩'][i]+'停止行程需填写大于 0 的实测角度。');
    }
  });
  if(errors.length){
    inputs.find(el=>el.hasAttribute('aria-invalid')).focus({preventScroll:true});
    return exportNotice('未生成。'+errors.join(' '));
  }
  try{
    cfg=Plan.validate({...cfg,brake});
    const header=Plan.header(cfg);
    const warning=(cfg.holding?'包含物料，所有姿态按带料检查。':'仅保护空爪，不能用于带料搬运。')+
      (cfg.sweep?'按空盘整圈检查。':'只适用于转盘固定在 3B 装配角度。');
    if(!confirm(warning+'已核实机械零位、方向、行程、实车包络和最坏制动距离？仅生成离线文件。'))
      return exportNotice('已取消，未下载文件。');
    headerURL=URL.createObjectURL(new Blob([header],{type:'application/octet-stream'}));
    const link=document.createElement('a');
    link.href=headerURL;link.download='GimbalGeometry.h';link.textContent='重新下载 GimbalGeometry.h';
    exportNotice('头文件已生成，请查看浏览器下载记录。将文件放入 UniversalCar/Task 后重新编译。',true);
    exportStatus.append(document.createElement('br'),link);
    exportStatus.scrollIntoView({block:'nearest'});
    link.click();
  }catch(e){exportNotice('未生成。'+e.message)}
};
rebuild(cfg);
