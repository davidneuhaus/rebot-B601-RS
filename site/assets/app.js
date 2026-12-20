// Minimal: Videos nur abspielen, wenn sichtbar; native Controls für Ton/Vollbild behalten; Tastaturnavigation ←/→ auf Eintragsseiten.
document.querySelectorAll('figure.video video').forEach(v=>{
  if('IntersectionObserver' in window){
    new IntersectionObserver(es=>es.forEach(e=>e.isIntersecting?v.play().catch(()=>{}):v.pause()),{threshold:.4}).observe(v);
  }
});
document.addEventListener('keydown',e=>{
  if(e.target.matches('input,textarea')||e.metaKey||e.ctrlKey)return;
  const a=document.querySelector(e.key==='ArrowLeft'?'.pager .prev':e.key==='ArrowRight'?'.pager .next:not(.end)':null);
  if(a)location.href=a.href;
});
