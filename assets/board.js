(() => {
  const root = document.querySelector("#board");
  if (!root) return;
  const data = JSON.parse(document.querySelector("#project-data").textContent);
  const cn = document.documentElement.lang === "zh-CN", t=(en,zh)=>cn?zh:en, local=pair=>pair[cn?1:0];
  const node=(tag,cls,value)=>{const n=document.createElement(tag);if(cls)n.className=cls;if(value)n.textContent=value;return n;};
  const byId=new Map(data.tasks.map(task=>[task.id,task]));
  // Goals are tasks without a parent; subtasks name their goal in "parent".
  const kids=id=>data.tasks.filter(x=>x.parent===id);
  const goalOf=id=>{let task=byId.get(id);while(task&&task.parent&&byId.has(task.parent))task=byId.get(task.parent);return task?task.id:id;};
  const isGoal=task=>!task.parent, isLeaf=task=>!kids(task.id).length;
  const family=task=>[task,...kids(task.id)];
  const swim=root.querySelector("#swimlanes"), wires=root.querySelector("#wires"), detail=root.querySelector("#task-detail");
  const branch=root.querySelector("#branch-filter"), owner=root.querySelector("#owner-filter"), status=root.querySelector("#status-filter");
  const edges=root.querySelector("#all-edges");
  const labels={planned:t("Planned","计划中"),active:t("In progress","进行中"),done:t("Done","已完成")};
  const all=t("All","全部"), unassigned=t("Unassigned","待分工"), unscheduled=t("Unscheduled","待排期");
  let view="roadmap", selected=null;
  // Dates as local YYYY-MM-DD strings; day arithmetic in whole days.
  const pad=n=>String(n).padStart(2,"0");
  const isoDay=d=>d.getFullYear()+"-"+pad(d.getMonth()+1)+"-"+pad(d.getDate());
  const parseDay=s=>{const [y,m,d]=s.split("-").map(Number);return new Date(y,m-1,d);};
  const addDays=(s,n)=>{const d=parseDay(s);d.setDate(d.getDate()+n);return isoDay(d);};
  const daysBetween=(a,b)=>Math.round((parseDay(b)-parseDay(a))/864e5);
  const today=isoDay(new Date());
  // Semantic tags in the to-do list: timing, readiness and who may pick the task up.
  function tags(task){
    const out=[];
    if(task.status!=="done"&&task.dates){
      const left=daysBetween(today,task.dates[1]);
      if(left<0)out.push(["overdue",t("Overdue","已逾期"),t("The target end date has passed","暂定结束日期已过")]);
      else if(left<=3)out.push(["due",left===0?t("Due today","今天到期"):t("Due in "+left+" d",left+" 天内到期"),t("Target end ","暂定结束 ")+task.dates[1]]);
    }
    if(task.status==="planned"){
      const open=task.depends.filter(id=>byId.has(id)&&byId.get(id).status!=="done");
      if(open.length)out.push(["waiting",t("Waiting on "+open.length,"等待前置 "+open.length+" 项"),open.map(id=>local(byId.get(id).title)).join(" · ")]);
      else out.push(["ready",t("Ready to start","可开始"),t("Every prerequisite is done","前置任务都已完成")]);
    }
    if(task.status!=="done"&&!task.owners.length)out.push(["claim",t("Open to claim","待认领"),t("No owner yet: add your initials to claim it","还没有负责人：填上你的缩写即可认领")]);
    return out;
  }
  function tagNodes(task){return tags(task).map(([kind,label,tip])=>{const n=node("span","tag tag-"+kind,label);n.title=tip;return n;});}
  function options(select,choices){choices.forEach(([value,name])=>select.add(new Option(name,value)));}
  options(branch,[["",all],...Array.from(new Set([...data.tasks,...data.log].map(x=>x.branch).filter(Boolean))).sort().map(b=>[b,b]),["none",t("No branch assigned","未关联分支")]]);
  options(owner,[["",all],...Array.from(new Set(data.tasks.flatMap(x=>x.owners))).sort().map(v=>[v,v]),["none",unassigned]]);
  options(status,[["open",t("Open tasks","未完成")],["all",all],...Object.entries(labels)]);
  function matches(x){return !branch.value || (branch.value==="none"?!x.branch:x.branch===branch.value);}
  function dates(task){
    if(!task.dates)return task.status==="done"?t("Date not recorded","完成日期未记"):unscheduled;
    const [start,end]=task.dates;
    return (task.status==="done"?"":t("Target ","暂定 ")) + (start===end?start:start+" → "+end.slice(start.slice(0,4)===end.slice(0,4)?5:0));
  }
  function goalDates(task){
    const all=family(task).filter(x=>x.dates&&x.status!=="done").flatMap(x=>x.dates).sort();
    if(!all.length)return dates(task);
    const start=all[0],end=all[all.length-1];
    return t("Target ","暂定 ")+(start===end?start:start+" → "+end.slice(start.slice(0,4)===end.slice(0,4)?5:0));
  }
  function avatars(task){
    const group=node("span","avatars");
    task.owners.forEach(id=>{const a=node("span","avatar av-"+id,id);a.title=t("Owner ","负责人 ")+id;group.append(a);});
    if(!task.owners.length)group.append(node("span","unassigned",unassigned));
    return group;
  }
function card(task) {
    const button=node("button","task");
    button.type="button";button.dataset.task=task.id;button.dataset.lane=task.lane;
    button.setAttribute("aria-pressed",String(selected===task.id));
    const meta=node("span","task-meta");
    const sub=kids(task.id);
    meta.append(node("span","",sub.length?goalDates(task):dates(task)),avatars(task));
    button.append(node("strong","",local(task.title)),meta);
    if(sub.length){
      const done=sub.filter(x=>x.status==="done").length, active=sub.filter(x=>x.status==="active").length;
      const bar=node("span","task-progress");bar.title=t(done+" of "+sub.length+" subtasks done",sub.length+" 项子任务中已完成 "+done+" 项");
      const fill=node("span","task-progress-done");fill.style.width=(100*done/sub.length)+"%";
      const run=node("span","task-progress-active");run.style.width=(100*active/sub.length)+"%";
      bar.append(fill,run);
      button.append(bar,node("small","task-count",t(done+"/"+sub.length+" done"+(active?" · "+active+" in progress":""),"已完成 "+done+"/"+sub.length+(active?" · 进行中 "+active:""))));
    }
    if(task.branch)button.append(node("small","branch-tag",task.branch));
    if(task.status!=="planned")button.append(node("small","task-status",labels[task.status]));
    button.onclick=e=>selectTask(task.id,e.detail===0?"keyboard":"pointer");return button;
  }
  function taskLink(id) {
    const b=node("button","text-link",local(byId.get(id).title));
    b.type="button";b.onclick=()=>selectTask(id,true);return b;
  }
  function infoRow(list,title,items){const dt=node("dt","",title),dd=node("dd");items.forEach((item,i)=>{if(i)dd.append(" · ");dd.append(item);});if(!items.length)dd.textContent="—";list.append(dt,dd);}
  function taskContent(task) {
    const attrs=node("dl","task-attrs");
    infoRow(attrs,t("Task id","任务 id"),[node("code","task-id",task.id)]);
    infoRow(attrs,t("Phase / lane","阶段 / 泳道"),[local(data.phases[task.phase]),local(data.lanes[task.lane])]);
    infoRow(attrs,t("Date / state","日期 / 状态"),[dates(task),labels[task.status]]);
    infoRow(attrs,t("Owners","负责人"),[avatars(task)]);
    if(task.branch){const a=node("a","",task.branch);a.href=root.dataset.repo+"/tree/"+task.branch;infoRow(attrs,t("Branch","分支"),[a]);}
    if(task.parent&&byId.has(task.parent))infoRow(attrs,t("Part of","所属目标"),[taskLink(task.parent)]);
    const own=new Set(family(task).map(x=>x.id)), sub=kids(task.id);
    const pre=[...new Set(family(task).flatMap(x=>x.depends))].filter(id=>!own.has(id)&&byId.has(id));
    const post=data.tasks.filter(x=>!own.has(x.id)&&x.depends.some(id=>own.has(id))).map(x=>x.id);
    infoRow(attrs,sub.length?t("Prerequisites (of its subtasks)","前置任务（含子任务）"):t("Prerequisites","前置任务"),pre.map(taskLink));
    infoRow(attrs,sub.length?t("Successors (of its subtasks)","后续任务（含子任务）"):t("Successors","后续任务"),post.map(taskLink));
    const out=[node("p","",local(task.detail)),attrs];
    if(sub.length){
      const list=node("ul","subtasks");
      sub.forEach(x=>{
        const li=node("li","subtask st-"+x.status);li.dataset.lane=x.lane;
        li.append(node("span","subtask-state",labels[x.status]),taskLink(x.id),node("span","subtask-meta",dates(x)),avatars(x));
        list.append(li);
      });
      out.push(node("strong","subtasks-head",t("Subtasks","子任务")),list);
    }
    return out;
  }
  function inlineSelection() {
    for(const button of root.querySelectorAll(".todo-toggle")) {
      const open=button.dataset.task===selected;
      button.setAttribute("aria-expanded",String(open));
      document.getElementById(button.getAttribute("aria-controls")).hidden=!open;
    }
  }
  const hint=node("button","detail-hint",t("Task details below ↓","任务详情在下方 ↓"));
  hint.type="button";hint.hidden=true;root.append(hint);
  hint.onclick=()=>{detail.scrollIntoView({block:"start",behavior:"smooth"});hideHint();};
  function hideHint(){hint.hidden=true;}
  function showHint(){
    const r=detail.getBoundingClientRect();
    hint.hidden=!(r.top>window.innerHeight-40);
  }
  window.addEventListener("scroll",()=>{if(!hint.hidden&&detail.getBoundingClientRect().top<window.innerHeight-80)hideHint();},{passive:true});
  function selectTask(id,focus) {
    const task=byId.get(id);if(!task)return;
    selected=id;
    if(view==="todo"){
      if(!document.getElementById("todo-toggle-"+id)){
        if(!matches(task))branch.value="";
        if(!matchesOwner(task))owner.value="";
        if(!matchesStatus(task))status.value="all";
        display();
      }
      inlineSelection();
      if(focus)document.getElementById("todo-toggle-"+id).focus();
    } else {
      const goal=goalOf(id);
      swim.querySelectorAll("[data-task]").forEach(c=>c.setAttribute("aria-pressed",String(c.dataset.task===goal)));
      const header=node("div","detail-head"),close=node("button","",t("Close","关闭"));
      close.onclick=()=>{
        selected=null;detail.hidden=true;hideHint();
        const card=swim.querySelector('[data-task="'+goalOf(id)+'"]');
        if(card){card.setAttribute("aria-pressed","false");card.focus();}
        syncUrl();lines();
      };
      const head=node("strong","",local(task.title));
      if(task.parent&&byId.has(task.parent)){const up=node("small","detail-parent",local(byId.get(task.parent).title)+" ›");head.prepend(up);}
      header.append(head,close);
      detail.replaceChildren(header,...taskContent(task));detail.hidden=false;
      detail.tabIndex=-1;
      if(focus==="pointer"){
        // A mouse click keeps the page still; a hint offers the details if they are below the fold.
        detail.focus({preventScroll:true});showHint();
      } else if(focus){
        detail.scrollIntoView({block:"nearest",behavior:"smooth"});detail.focus({preventScroll:true});
      }
      lines();
    }
    syncUrl();
  }
  function drawBoard(){
    swim.querySelectorAll(".swim-row").forEach(r=>r.remove());
    const header=node("div","swim-row phase-head");header.append(node("div","lane-name",t("Workstream","工作泳道")));
    data.phases.forEach((p,i)=>{const item=node("div","phase");item.append(node("small","",String(i+1).padStart(2,"0")),node("strong","",local(p)));const targets=data.tasks.filter(x=>x.phase===i&&x.dates&&x.status!=="done").flatMap(x=>x.dates).sort();
      const range=targets.length?t("Target ","暂定 ")+targets[0]+" → "+targets[targets.length-1].slice(5):unscheduled;
      item.append(node("span","phase-window",range));header.append(item);});swim.append(header);
    data.lanes.forEach((lane,l)=>{
      const row=node("div","swim-row");row.dataset.lane=l;row.append(node("div","lane-name",local(lane)));
      data.phases.forEach((_,p)=>{
        const cell=node("div","phase-cell");data.tasks.filter(x=>isGoal(x)&&x.lane===l&&x.phase===p&&family(x).some(matches)).forEach(x=>cell.append(card(x)));row.append(cell);
      });swim.append(row);
    });requestAnimationFrame(lines);
  }
  const svgNS="http://www.w3.org/2000/svg";
  function lines(){
    if(view!=="roadmap"||!swim.clientWidth)return;
    wires.replaceChildren();
    const defs=document.createElementNS(svgNS,"defs");
    ["edge","active-edge"].forEach(id=>{const marker=document.createElementNS(svgNS,"marker");for(const [k,v] of Object.entries({id,viewBox:"0 0 8 8",refX:7,refY:4,markerWidth:5,markerHeight:5,orient:"auto"}))marker.setAttribute(k,v);const tri=document.createElementNS(svgNS,"path");tri.setAttribute("d","M0,0 L8,4 L0,8 Z");tri.setAttribute("fill",id==="edge"?"#8b98a7":"#285d98");marker.append(tri);defs.append(marker);});wires.append(defs);
    const bounds=swim.getBoundingClientRect(), cards=new Map();
    swim.querySelectorAll("[data-task]").forEach(c=>cards.set(c.dataset.task,c.getBoundingClientRect()));
    const pairs=new Map(), sel=selected?goalOf(selected):null;
    for(const dest of data.tasks)for(const dep of dest.depends){
      const src=goalOf(dep),to=goalOf(dest.id);
      if(src!==to&&byId.has(src))pairs.set(src+"→"+to,[src,to]);
    }
    for(const [src,destId] of pairs.values()){
      const dest=byId.get(destId);
      {
        const a=cards.get(src),b=cards.get(dest.id);if(!a||!b)continue;
        const active=sel===src||sel===dest.id;
        if(!active&&!edges.checked)continue;
        const same=Math.abs(a.left-b.left)<3;
        const x=(same?a.left:a.right)-bounds.left,y=a.top+a.height/2-bounds.top;
        const u=b.left-bounds.left-2,v=b.top+b.height/2-bounds.top;
        const track=same?x-8:(x+u)/2;
        const p=document.createElementNS(svgNS,"path");
        p.setAttribute("d","M "+x+" "+y+" H "+track+" V "+v+" H "+u);
        p.setAttribute("class",active?"edge active":"edge");p.setAttribute("marker-end","url(#"+(active?"active-edge":"edge")+")");wires.append(p);
      }
    }
  }
function matchesOwner(task) {
    return !owner.value || (owner.value==="none" ? !task.owners.length : task.owners.includes(owner.value));
  }
  function matchesStatus(task) {
    return status.value==="all" || (status.value==="open" ? task.status!=="done" : task.status===status.value);
  }
  function drawTodo() {
    const list=root.querySelector("#todo-list");list.replaceChildren();
    const shown=data.tasks.filter(x=>isLeaf(x)&&matches(x)&&matchesOwner(x)&&matchesStatus(x));
    shown.sort((a,b)=>(a.dates?.[0]||"9999").localeCompare(b.dates?.[0]||"9999"));
    for(const task of shown) {
      const row=node("div","todo-entry"),button=node("button","todo-toggle");
      button.type="button";button.dataset.task=task.id;button.dataset.lane=task.lane;
      const content=node("div","todo-content inspector"), name=node("span","todo-title");
      button.id="todo-toggle-"+task.id;content.id="todo-detail-"+task.id;
      button.setAttribute("aria-controls",content.id);content.setAttribute("aria-labelledby",button.id);
      content.setAttribute("role","region");content.append(...taskContent(task));
      const meta=node("span","task-meta");meta.append(dates(task),avatars(task),...tagNodes(task));
      if(task.parent&&byId.has(task.parent))name.append(node("small","todo-parent",local(byId.get(task.parent).title)));
      name.append(node("strong","",local(task.title)),meta);
      const state=node("span","todo-state");state.append(node("span","state-pill sp-"+task.status,labels[task.status]));
      button.append(node("span","chevron"),name,node("span","todo-lane",local(data.lanes[task.lane])),state);
      button.onclick=()=>{selected=selected===task.id?null:task.id;inlineSelection();syncUrl();};
      row.append(button,content);list.append(row);
    }
    if(!shown.length)list.append(node("p","muted",t("No tasks match these filters.","当前筛选条件下没有任务。")));
    inlineSelection();return shown.length;
  }
  function drawLog(){
    const target=root.querySelector("#log");target.replaceChildren();
    const entries=data.log.filter(matches).sort((a,b)=>b.date.localeCompare(a.date));
    entries.forEach(x=>{const row=node("div","log-row"),date=node("time","",x.date);date.dateTime=x.date;
      const copy=node("div");copy.append(node("strong","",local(x.title)),node("p","",local(x.note)));
      const links=node("div","log-links");
      (x.reports||[]).forEach(r=>{
        const a=node("a","log-report",local(r.label));
        a.href=root.dataset.guides+r.page+(cn?"_CN":"")+"/"+(r.anchor?"#"+r.anchor:"");links.append(a);
      });
      if(x.branch&&x.url){
        const link=node("a","log-branch",x.branch+" ↗");link.href=root.dataset.repo+x.url;links.append(link);
      }
      if(links.childElementCount)copy.append(links);
      row.append(date,copy);target.append(row);});
    if(!entries.length)target.append(node("p","muted",t("No dated events for this branch.","该分支尚无带日期的日志。")));
    return entries.length;
  }
  // Weekly brief: the work log of one week (Monday to Sunday), grouped by goal, for the
  // group or one person; copied or downloaded as a two-level Markdown list.
  const week=root.querySelector("#brief-week"), who=root.querySelector("#brief-who");
  const mondayOf=day=>addDays(day,-((parseDay(day).getDay()+6)%7));
  const thisMonday=mondayOf(today), lastMonday=addDays(thisMonday,-7);
  const firstLog=data.log.map(x=>x.date).sort()[0]||lastMonday;
  const weeks=[];for(let m=thisMonday;m>=mondayOf(firstLog)&&weeks.length<26;m=addDays(m,-7))weeks.push(m);
  const span=m=>m+" – "+addDays(m,6).slice(5);
  weeks.forEach(m=>week.add(new Option((m===thisMonday?t("This week ","本周 "):m===lastMonday?t("Last week ","上周 "):"")+span(m),m)));
  week.value=lastMonday;
  const people=Array.from(new Set([...data.tasks.flatMap(x=>x.owners),...data.log.flatMap(x=>x.owners||[])])).sort();
  options(who,[["",t("Group","小组")],...people.map(p=>[p,p])]);
  function logOwners(entry){
    if(entry.owners&&entry.owners.length)return entry.owners;
    return Array.from(new Set((entry.tasks||[]).filter(id=>byId.has(id)).flatMap(id=>byId.get(id).owners)));
  }
  function isoWeek(day){const d=parseDay(day);d.setDate(d.getDate()+3-(d.getDay()+6)%7);const jan4=new Date(d.getFullYear(),0,4);
    return d.getFullYear()+"-W"+pad(1+Math.round(((d-jan4)/864e5-3+(jan4.getDay()+6)%7)/7));}
  function briefGroups(){
    const from=week.value,to=addDays(from,6),person=who.value,groups=new Map();
    const other=t("Other work","其他工作");let seq=0;
    const add=(goalId,date,text,owners)=>{
      const key=goalId&&byId.has(goalId)?local(byId.get(goalId).title):other;
      if(!groups.has(key))groups.set(key,[]);
      groups.get(key).push({date,seq:seq++,text:text+(!person&&owners.length?" — "+owners.join(", "):"")});
    };
    for(const entry of [...data.log].reverse()){            // the log is newest first; within a day keep the written order
      if(entry.date<from||entry.date>to||!matches(entry))continue;
      const owners=logOwners(entry);if(person&&!owners.includes(person))continue;
      const first=(entry.tasks||[]).find(id=>byId.has(id));
      add(first?goalOf(first):null,entry.date,entry.date.slice(5)+" "+local(entry.title),owners);
    }
    for(const task of data.tasks){
      if(task.status!=="done"||!task.dates||task.dates[1]<from||task.dates[1]>to||!isLeaf(task)||!matches(task))continue;
      if(person&&!task.owners.includes(person))continue;
      add(goalOf(task.id),task.dates[1],"✓ "+t("Done: ","完成：")+local(task.title),task.owners);
    }
    const list=[...groups.entries()].map(([name,items])=>[name,items.sort((a,b)=>a.date.localeCompare(b.date)||a.seq-b.seq)]);
    list.sort((a,b)=>(a[0]===other)-(b[0]===other)||b[1].length-a[1].length);
    return list;
  }
  function briefTitle(){return t("Remibot weekly brief","Remibot 周报")+" · "+week.value+" – "+addDays(week.value,6)+" · "+(who.value||t("Group","小组"));}
  function briefMarkdown(groups){
    const lines=["**"+briefTitle()+"**",""];
    if(!groups.length)lines.push("- "+t("No work logged this week.","本周没有记录的工作。"));
    groups.forEach(([name,items])=>{lines.push("- "+name);items.forEach(i=>lines.push("  - "+i.text));});
    return lines.join("\n")+"\n";
  }
  function drawBrief(){
    const groups=briefGroups(), preview=root.querySelector("#brief-preview");preview.replaceChildren();
    preview.append(node("strong","brief-title",briefTitle()));
    const top=node("ul","brief-list");
    groups.forEach(([name,items])=>{const li=node("li","",name),sub=node("ul");items.forEach(i=>sub.append(node("li",i.text.startsWith("✓")?"brief-done":"",i.text)));li.append(sub);top.append(li);});
    if(!groups.length)top.append(node("li","muted",t("No work logged this week.","本周没有记录的工作。")));
    preview.append(top);
    root.querySelector("#brief-copy").onclick=async e=>{
      const text=briefMarkdown(briefGroups()),button=e.currentTarget;
      try{await navigator.clipboard.writeText(text);}catch(_){const area=node("textarea");area.value=text;document.body.append(area);area.select();document.execCommand("copy");area.remove();}
      button.textContent=t("Copied","已复制");setTimeout(()=>button.textContent=t("Copy Markdown","复制 Markdown"),1500);
    };
    root.querySelector("#brief-download").onclick=()=>{
      const blob=new Blob([briefMarkdown(briefGroups())],{type:"text/markdown"}),a=node("a");
      a.href=URL.createObjectURL(blob);a.download="remibot-brief-"+isoWeek(week.value)+"-"+(who.value||"group")+".md";a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
    };
    return groups.reduce((n,g)=>n+g[1].length,0);
  }
  function syncUrl(){
    const u=new URL(location.href);u.searchParams.set("view",view);
    if(selected)u.searchParams.set("task",selected);else u.searchParams.delete("task");
    if(branch.value)u.searchParams.set("branch",branch.value);else u.searchParams.delete("branch");
    if(view==="brief"){u.searchParams.set("week",week.value);if(who.value)u.searchParams.set("who",who.value);else u.searchParams.delete("who");}
    else{u.searchParams.delete("week");u.searchParams.delete("who");}
    history.replaceState(null,"",u);document.querySelectorAll(".languages a").forEach(a=>{const target=new URL(a.href);target.search=u.search;a.href=target;});
  }
  function display(){
    root.querySelectorAll("[data-view]").forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.view===view)));
    ["roadmap","todo","log","brief"].forEach(id=>root.querySelector("#"+id).hidden=id!==view);
    edges.closest("label").hidden=view!=="roadmap";
    let count;
    if(view==="roadmap"){drawBoard();count=data.tasks.filter(isGoal).filter(x=>family(x).some(matches)).length;}
    if(view==="todo")count=drawTodo();
    if(view==="log")count=drawLog();
    if(view==="brief")count=drawBrief();
    root.querySelector("#board-summary").textContent=view==="brief"?(count+t(" items"," 条")):view==="log"?(count+t(" dated events"," 条工作记录")):
      view==="roadmap"?(count+t(" goals · "," 个目标 · ")+data.tasks.filter(x=>!isGoal(x)).length+t(" subtasks"," 项子任务")+" · "+t("3 phases · 5 workstreams","3 个阶段 · 5 条泳道")):
      (count+t(" tasks"," 项任务")+" · "+t("subtasks and goals without subtasks","子任务及无子任务的目标"));
    detail.hidden=view!=="roadmap"||!selected;
    if(selected && (view==="roadmap"||view==="todo"))selectTask(selected,false);
    syncUrl();
  }
  const query=new URLSearchParams(location.search);
  if(["roadmap","todo","log","brief"].includes(query.get("view")))view=query.get("view");
  if([...week.options].some(o=>o.value===query.get("week")))week.value=query.get("week");
  if([...who.options].some(o=>o.value===query.get("who")))who.value=query.get("who");
  if([...branch.options].some(o=>o.value===query.get("branch")))branch.value=query.get("branch");
  if(byId.has(query.get("task")))selected=query.get("task");
  root.querySelectorAll("[data-view]").forEach(b=>b.onclick=()=>{view=b.dataset.view;display();});
  [branch,owner,status,week,who].forEach(select=>select.onchange=()=>{selected=null;display();});
  edges.onchange=lines;
  new ResizeObserver(()=>requestAnimationFrame(lines)).observe(swim);display();
  // Arriving from a link with ?task= (e.g. the experiment roadmap): show that task's details.
  if(selected&&view=="roadmap")requestAnimationFrame(()=>detail.scrollIntoView({block:"start"}));
})();
