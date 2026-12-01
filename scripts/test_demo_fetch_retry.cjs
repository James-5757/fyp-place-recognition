const fs=require('fs'),vm=require('vm'),assert=require('assert/strict');const c={AbortController,setTimeout,clearTimeout,fetch:()=>{}};vm.createContext(c);vm.runInContext(fs.readFileSync('demo/stage20_gnss/fetch_json.js','utf8').replace('export async function','async function')+';this.test=fetchJSON',c);
(async()=>{let n=0;const result=await c.test('state',{fetcher:async()=>{if(++n<3)throw Error('connection reset');return {ok:true,json:async()=>({K:14})}},delay:async()=>{}});assert.equal(n,3);assert.equal(result.K,14);
 n=0;await assert.rejects(c.test('missing',{fetcher:async()=>{n++;return {ok:false,status:404}},delay:async()=>{}}),/404/);assert.equal(n,1);
 n=0;await assert.rejects(c.test('offline',{fetcher:async()=>{n++;throw Error('offline')},delay:async()=>{}}),/press Play/);assert.equal(n,3);
 console.log('PASS transient retries, permanent404 no retry, exhausted request gives recoverable message');})().catch(e=>{console.error(e);process.exitCode=1});
