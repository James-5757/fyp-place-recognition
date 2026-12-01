// Retry transient transport failures without substituting a different map state.
export async function fetchJSON(url,{attempts=3,timeoutMs=20000,fetcher=fetch,delay=ms=>new Promise(r=>setTimeout(r,ms))}={}){
 for(let n=0;n<attempts;n++){
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),timeoutMs);
  try{
   const response=await fetcher(url,{signal:controller.signal});
   if(!response.ok){const e=Error(`HTTP ${response.status}`);e.permanent=response.status>=400&&response.status<500&&![408,429].includes(response.status);throw e;}
   return await response.json();
  }catch(e){
   if(e.permanent||e instanceof SyntaxError||n===attempts-1)throw Error(`Could not load ${url}: ${e.message}. Check the demo server and press Play to retry.`,{cause:e});
  }finally{clearTimeout(timer);}
  await delay(300*2**n);
 }
}
