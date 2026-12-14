const el=id=>document.getElementById(id);
let report=null, sample=false;
el("sample").onclick=()=>{sample=true;el("file").value="";el("status").textContent="Synthetic sample selected";};
el("file").onchange=()=>{sample=false;};
el("run").onclick=async()=>{
 report=null;el("download").disabled=true;el("run").disabled=true;el("result").textContent="";
 try{
 const f=el("file").files[0];
 if(!sample&&!f)throw Error("Select a CSV or sample");
 if(f&&f.size>5000000)throw Error("File too large");
 const body=sample?"asset_id,measurement,reference,measurement_sigma,reference_sigma,coverage\nA,50.2,50,.1,.1,1\nB,55,50,.1,.1,1\nC,52,50,.5,.1,.9":await f.text();
 const q=new URLSearchParams({tolerance:el("tol").value,coverage:el("cov").value});
 const res=await fetch("/verify?"+q,{method:"POST",headers:{"Content-Type":"text/csv"},body});
 const data=await res.json();if(!res.ok)throw Error(data.error);
 report=data;el("status").textContent=Object.entries(data.counts).map(([k,v])=>k+": "+v).join(" | ");
 el("result").textContent=JSON.stringify(data,null,2);el("download").disabled=false;
 }catch(e){el("status").textContent=e.message;}finally{el("run").disabled=false;}
};
el("download").onclick=()=>{if(!report)return;const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:"application/json"}));const a=document.createElement("a");a.href=url;a.download="vitarana-report.json";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
