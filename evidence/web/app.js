const el=id=>document.getElementById(id);
let report=null, sample=false, revision=0;
function invalidate(message="Inputs changed; verify again"){
 ++revision;report=null;el("download").disabled=true;
 el("result").textContent="";el("status").textContent=message;
}
el("sample").onclick=()=>{sample=true;el("file").value="";invalidate("Synthetic sample selected");};
el("file").onchange=()=>{sample=false;invalidate();};
for(const id of ["tol","cov"]){
 el(id).addEventListener("input",()=>invalidate());
 el(id).addEventListener("change",()=>invalidate());
}
el("run").onclick=async()=>{
 if(el("run").disabled)return;
 invalidate("Verifying...");
 const token=revision;
 el("run").disabled=true;
 try{
 const f=el("file").files[0], useSample=sample;
 const q=new URLSearchParams({tolerance:el("tol").value,coverage:el("cov").value});
 if(!useSample&&!f)throw Error("Select a CSV or sample");
 if(f&&f.size>5000000)throw Error("File too large");
 const body=useSample?"asset_id,measurement,reference,measurement_sigma,reference_sigma,coverage\nA,50.2,50,.1,.1,1\nB,55,50,.1,.1,1\nC,52,50,.5,.1,.9":await f.arrayBuffer();
 if(token!==revision)return;
 const res=await fetch("/verify?"+q,{method:"POST",headers:{"Content-Type":"text/csv"},body});
 const data=await res.json();
 if(token!==revision)return;
 if(!res.ok)throw Error(data.error);
 report=data;el("status").textContent=Object.entries(data.counts).map(([k,v])=>k+": "+v).join(" | ");
 el("result").textContent=JSON.stringify(data,null,2);el("download").disabled=false;
 }catch(e){if(token===revision)el("status").textContent=e.message;}finally{el("run").disabled=false;}
};
el("download").onclick=()=>{if(!report||el("download").disabled)return;const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:"application/json"}));const a=document.createElement("a");a.href=url;a.download="vitarana-report.json";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
