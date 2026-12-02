#pragma once
#include <Arduino.h>

// Trang web cấu hình (chạy offline, không cần Internet)
const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>LineBot Setup</title>
<style>
:root{--bg:#10141a;--card:#1a2029;--line:#2c3542;--tx:#e6ebf2;--mu:#8e9bad;--ac:#4aa8ff;--ok:#3fcf8e;--warn:#ffb547;--r:#ff8a65}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--tx);font:15px system-ui,sans-serif;padding:0 12px 150px;max-width:560px;margin:auto}
h1{font-size:18px;margin:14px 0 8px}
nav{display:flex;gap:6px;position:sticky;top:0;background:var(--bg);padding:6px 0;z-index:2}
nav button{flex:1}
button{background:var(--card);color:var(--tx);border:1px solid var(--line);border-radius:10px;padding:11px 8px;font:inherit}
button.on,button.pri{background:var(--ac);border-color:var(--ac);color:#06121f;font-weight:600}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;margin:10px 0}
.card h2{font-size:13px;color:var(--mu);margin:0 0 10px;font-weight:600;text-transform:uppercase}
.bars{display:flex;gap:5px;height:150px}
.b{flex:1;display:flex;flex-direction:column;align-items:center;font-size:11px;color:var(--mu)}
.tr{flex:1;width:100%;background:#0b0e13;border-radius:5px;position:relative;overflow:hidden}
.fl{position:absolute;bottom:0;left:0;right:0;background:var(--ac);height:0}
.na .tr{background:repeating-linear-gradient(45deg,#0b0e13 0 5px,#252d39 5px 10px)}
.v{color:var(--tx);font-variant-numeric:tabular-nums;margin-top:3px}
.err{position:relative;height:12px;background:#0b0e13;border-radius:6px;margin:6px 0}
.err:after{content:"";position:absolute;left:50%;top:-3px;bottom:-3px;width:1px;background:var(--mu)}
.err i{position:absolute;top:0;width:12px;height:12px;border-radius:6px;background:var(--ok);margin-left:-6px;display:none}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.st{background:#0b0e13;border-radius:8px;padding:8px}
.st small{color:var(--mu);display:block}
.st b{font-size:20px;font-variant-numeric:tabular-nums}
.note{font-size:13px;color:var(--mu);margin:8px 0 0}
.warn{color:var(--warn)}
.p{margin:0 0 14px}
.p label{display:flex;justify-content:space-between;align-items:center;gap:8px}
.p small{color:var(--mu);display:block;font-size:12px}
input[type=number]{width:100px;background:#0b0e13;color:var(--tx);border:1px solid var(--line);border-radius:8px;padding:7px;font:inherit;text-align:right}
input[type=range]{width:100%;accent-color:var(--ac);height:30px}
canvas{width:100%;display:block;background:#0b0e13;border-radius:8px;margin-bottom:8px}
.foot{position:fixed;bottom:0;left:0;right:0;background:var(--bg);border-top:1px solid var(--line);padding:10px 12px}
.foot div{display:flex;gap:8px;max-width:536px;margin:auto}
.foot button{flex:1}
#msg{text-align:center;font-size:13px;min-height:18px;margin-bottom:6px;color:var(--ok)}
section{display:none}section.on{display:block}
a{color:var(--ac)}
</style>
</head>
<body>
<h1>LineBot Setup <small id="link" class="warn"></small></h1>
<nav>
  <button data-tab="live" class="on">Cảm biến</button>
  <button data-tab="cfg">Thông số</button>
  <button data-tab="log">Lần chạy</button>
</nav>

<section id="live" class="on">
  <div class="card"><h2>Trực tiếp</h2>
    <div class="bars" id="bLive"></div>
    <p class="note" id="adcNote"></p>
    <p class="note">Lỗi (âm: line lệch trái, dương: lệch phải): <b id="errTx">—</b></p>
    <div class="err"><i id="errDot"></i></div>
    <p class="note warn" id="calNote"></p>
  </div>
  <div class="card"><h2>Encoder (đẩy xe bằng tay để thử)</h2>
    <div class="grid">
      <div class="st"><small>encL (xung/50 ms)</small><b id="spdL">0</b></div>
      <div class="st"><small>encR (xung/50 ms)</small><b id="spdR">0</b></div>
      <div class="st"><small>Tổng xung trái</small><b id="encL">0</b></div>
      <div class="st"><small>Tổng xung phải</small><b id="encR">0</b></div>
      <div class="st"><small>Khoảng cách (cm)</small><b id="dist">—</b></div>
    </div>
  </div>
  <div class="card"><h2>Ảnh chụp lúc bật Wi-Fi (đủ 8 cảm biến)</h2>
    <div class="bars" id="bSnap"></div>
    <p class="note">Lỗi: <b id="snapErr">—</b>. Đặt xe lên line rồi mới giữ BOOT để chụp đúng vị trí.</p>
  </div>
  <button id="calBtn" style="width:100%">Hiệu chuẩn cảm biến</button>
</section>

<section id="cfg"><form id="form"></form></section>

<section id="log">
  <div class="card"><h2>Nhật ký (tối đa 30 giây cuối)</h2>
    <p class="note" id="logNote">Đang tải…</p>
    <div id="logView" hidden>
      <p class="note">Lỗi (±3500)</p><canvas id="cErr" height="110"></canvas>
      <p class="note">8 cảm biến theo thời gian (trên: S1 trái, dưới: S8 phải)</p><canvas id="cHeat" height="96"></canvas>
      <p class="note">Encoder: <span style="color:var(--ac)">trái</span> / <span style="color:var(--r)">phải</span></p><canvas id="cEnc" height="100"></canvas>
      <input type="range" id="scrub" min="0" value="0">
      <p class="note" id="rowTx"></p>
      <div class="bars" id="bLog"></div>
    </div>
  </div>
  <div class="grid"><button id="reload">Tải lại</button><button id="dl">Tải file CSV</button></div>
</section>

<div class="foot"><div id="msg"></div>
  <div>
    <button id="save">Lưu</button>
    <button id="exit">Lưu &amp; Thoát</button>
    <button id="run" class="pri">Lưu &amp; Chạy</button>
  </div>
</div>

<script>
const $ = id => document.getElementById(id);
// key, tên, min, max, bước, giải thích
const GROUPS = [
 ["Bám line (PD)", [
  ["kp","Kp",0,0.3,0.001,"Lớn: bẻ lái mạnh; quá lớn thì lắc"],
  ["ki","Ki",0,0.001,0.00001,"Thường để 0"],
  ["kd","Kd",0,5,0.05,"Giảm lắc, hãm dao động"]]],
 ["Tốc độ", [
  ["base","base",0,255,1,"Tốc độ khi bám line"],
  ["max","max",0,255,1,"Tốc độ bánh tối đa"],
  ["min","min",-255,0,1,"Âm: cho phép bánh trong quay lùi"],
  ["trim","trim",-60,60,1,"Xe lệch trái khi đi thẳng thì tăng"],
  ["lost","lost",0,255,1,"Tốc độ xoay khi mất line"]]],
 ["Góc cua", [
  ["corner","corner",0,1,1,"1: bật xử lý góc gắt, 0: tắt"],
  ["cth","cth",0,4500,50,"Ngưỡng thấy góc. Cảm biến 0–1000 nên giá trị từ 1000 trở lên = không bao giờ kích hoạt"],
  ["tspd","tspd",0,255,1,"Tốc độ xoay khi cua"],
  ["tadv","tadv",0,500,5,"ms đi thẳng trước khi cua"]]],
 ["Tìm line", [
  ["tfull","tfull",200,10000,50,"ms để xoay đủ một vòng"],
  ["tcnt","tcnt",0,5000,1,"Xung encoder một vòng (0: dùng tfull)"]]]
];

function makeBars(id){
  const el = $(id);
  for(let i=0;i<8;i++) el.insertAdjacentHTML("beforeend",
    `<div class="b"><div class="tr"><div class="fl"></div></div><span class="v">—</span>S${i+1}</div>`);
}
function setBars(id, s){
  [...$(id).children].forEach((b,i)=>{
    const v = s ? s[i] : null, na = v===null || v<0;
    b.classList.toggle("na", !!s && na);
    b.querySelector(".fl").style.height = na ? 0 : v/10+"%";
    b.querySelector(".v").textContent = na ? "—" : v;
  });
}
["bLive","bSnap","bLog"].forEach(makeBars);

for(const [title, items] of GROUPS){
  let h = `<div class="card"><h2>${title}</h2>`;
  for(const [k,n,mn,mx,st,tip] of items)
    h += `<div class="p"><label><span><b>${n}</b><small>${tip}</small></span>
      <input type="number" inputmode="decimal" name="${k}" min="${mn}" max="${mx}" step="any"></label>
      <input type="range" data-for="${k}" min="${mn}" max="${mx}" step="${st}"></div>`;
  $("form").insertAdjacentHTML("beforeend", h+"</div>");
}
const form = $("form");
const num = k => form.querySelector(`input[name="${k}"]`);
const rng = k => form.querySelector(`input[data-for="${k}"]`);
form.addEventListener("input", e=>{
  const t = e.target;
  if(t.dataset.for) num(t.dataset.for).value = t.value;
  else rng(t.name).value = t.value;
});
form.addEventListener("submit", e=>e.preventDefault());

function fill(p){ for(const k in p) if(num(k)){ num(k).value = p[k]; rng(k).value = p[k]; } }
let loaded = false;
async function loadParams(){ fill(await (await get("/params")).json()); loaded = true; }

async function get(url, opt){
  const c = new AbortController(), t = setTimeout(()=>c.abort(), 4000);
  try{
    const r = await fetch(url, {cache:"no-store", signal:c.signal, ...opt});
    if(!r.ok) throw new Error(r.status);
    // đọc hết nội dung trong thời gian chờ
    const body = await r.text();
    return {text:async()=>body, json:async()=>JSON.parse(body)};
  } finally { clearTimeout(t); }
}

const say = (m, bad) => { $("msg").textContent = m; $("msg").style.color = bad ? "var(--warn)" : "var(--ok)"; };

async function save(then){
  if(!loaded){ say("Chưa đọc được thông số từ xe", true); return; }
  if(then==="run" && !confirm("Tắt Wi-Fi và cho xe chạy sau 3 giây?\nBấm nút BOOT để dừng.")) return;
  const body = new URLSearchParams(new FormData(form));
  if(then) body.set("then", then);
  try{
    fill(await (await get("/save", {method:"POST", body})).json());
    say(then==="run" ? "Đã lưu. Xe chạy sau 3 giây." : then==="exit" ? "Đã lưu. Wi-Fi đang tắt." : "Đã lưu vào flash");
  }catch(e){ say("Lỗi: chưa lưu được, kiểm tra Wi-Fi", true); }
}
$("save").onclick = ()=>save("");
$("exit").onclick = ()=>save("exit");
$("run").onclick = ()=>save("run");

$("calBtn").onclick = async ()=>{
  if(!confirm("Wi-Fi sẽ tắt khoảng 6 giây. Chờ 1 giây rồi quét xe qua lại trên line trong 4 giây. Sau đó nối lại Wi-Fi LineBot-Setup.")) return;
  try{ await get("/cal", {method:"POST"}); say("Đang hiệu chuẩn… nối lại Wi-Fi nếu bị ngắt"); }
  catch(e){ say("Không gửi được lệnh", true); }
};

document.querySelectorAll("nav button").forEach(b=>b.onclick=()=>{
  document.querySelectorAll("nav button,section").forEach(x=>x.classList.remove("on"));
  b.classList.add("on"); $(b.dataset.tab).classList.add("on");
  if(b.dataset.tab==="log") loadLog();
});

async function poll(){
  try{
    if(!loaded) await loadParams();
    if($("live").classList.contains("on") && !document.hidden){
      const d = await (await get("/data")).json();
      setBars("bLive", d.s);
      const na = d.s.map((v,i)=>v<0?"S"+(i+1):null).filter(Boolean);
      $("adcNote").textContent = na.length ? `${na.join(", ")} nối chân ADC2 nên không đọc được khi Wi-Fi bật. Xem ở ảnh chụp bên dưới hoặc tab Lần chạy.` : "";
      $("errTx").textContent = d.err===null ? (na.length ? "cần đủ 8 cảm biến" : "mất line") : d.err;
      $("errDot").style.display = d.err===null ? "none" : "block";
      if(d.err!==null) $("errDot").style.left = (50 + d.err/70)+"%";
      for(const k of ["encL","encR","spdL","spdR"]) $(k).textContent = d[k];
      $("dist").textContent = d.dist>=999 ? "—" : d.dist;
      $("calNote").textContent = !d.cal ? "Chưa hiệu chuẩn." : d.bad.length ? "Dải hiệu chuẩn hẹp ở: S"+d.bad.join(", S") : "";
      setBars("bSnap", d.snap && d.snap.s);
      $("snapErr").textContent = !d.snap ? "—" : d.snap.err===null ? "mất line" : d.snap.err;
    }
    $("link").textContent = "";
  }catch(e){ $("link").textContent = "· mất kết nối"; }
  setTimeout(poll, 250);
}

let rows = [], csv = "";
async function loadLog(){
  try{
    csv = await (await get("/log.csv")).text();
    rows = csv.trim().split("\n").slice(1).map(l=>l.split(",").map(Number));
    $("logView").hidden = !rows.length;
    $("logNote").textContent = rows.length ? `${rows.length} mẫu, ${((rows[rows.length-1][0]-rows[0][0])/1000).toFixed(1)} giây`
                                           : "Chưa có dữ liệu. Cho xe chạy một lần rồi quay lại đây.";
    if(rows.length){ $("scrub").max = rows.length-1; $("scrub").value = rows.length-1; draw(); }
  }catch(e){ $("logNote").textContent = "Không tải được nhật ký."; }
}
function ctxOf(id){
  const c = $(id), r = window.devicePixelRatio||1, w = c.clientWidth, h = +c.getAttribute("height");
  if(!c.dataset.h) c.dataset.h = h;
  const H = +c.dataset.h;
  c.width = w*r; c.height = H*r; c.style.height = H+"px";
  const g = c.getContext("2d"); g.setTransform(r,0,0,r,0,0);
  return [g,w,H];
}
function plot(g,w,col,fn,y){
  g.strokeStyle = col; g.lineWidth = 1.5; g.beginPath();
  let pen = false;
  rows.forEach((row,i)=>{
    const v = fn(row), x = i/Math.max(1,rows.length-1)*w;
    if(v===null){ pen=false; return; }
    pen ? g.lineTo(x,y(v)) : g.moveTo(x,y(v)); pen = true;
  });
  g.stroke();
}
function cursor(g,w,h){
  const x = $("scrub").value/Math.max(1,rows.length-1)*w;
  g.fillStyle = "#fff"; g.fillRect(Math.min(x,w-1),0,1,h);
}
function draw(){
  if(!rows.length) return;
  let [g,w,h] = ctxOf("cErr");
  g.fillStyle = "#2c3542"; g.fillRect(0,h/2,w,1);
  plot(g,w,"#3fcf8e", r=>r[2]?r[3]:null, v=>h/2 - v/3500*(h/2-4));
  cursor(g,w,h);
  [g,w,h] = ctxOf("cHeat");
  const cw = w/rows.length;
  rows.forEach((r,i)=>{ for(let s=0;s<8;s++){
    g.fillStyle = `rgba(74,168,255,${r[4+s]/1000})`; g.fillRect(i*cw, s*h/8, cw+0.6, h/8-1); }});
  cursor(g,w,h);
  [g,w,h] = ctxOf("cEnc");
  const m = Math.max(1, ...rows.map(r=>Math.max(Math.abs(r[12]),Math.abs(r[13]))));
  const y = v => h/2 - v/m*(h/2-4);
  g.fillStyle = "#2c3542"; g.fillRect(0,h/2,w,1);
  plot(g,w,"#4aa8ff", r=>r[12], y); plot(g,w,"#ff8a65", r=>r[13], y);
  cursor(g,w,h);
  const r = rows[$("scrub").value];
  setBars("bLog", r.slice(4,12));
  $("rowTx").textContent = `t=${(r[0]/1000).toFixed(2)} s · ${["FOLLOW","ADVANCE","TURN","SEARCH"][r[1]]} · lỗi ${r[2]?r[3]:"mất line"} · encL ${r[12]} · encR ${r[13]}`;
}
$("scrub").oninput = draw;
window.addEventListener("resize", draw);
$("reload").onclick = loadLog;
$("dl").onclick = ()=>{
  if(!csv){ say("Chưa có dữ liệu", true); return; }
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([csv],{type:"text/csv"}));
  a.download = "linebot_log.csv"; a.click();
};
poll();
</script>
</body>
</html>)HTML";
