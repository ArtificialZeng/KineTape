// Compare the deployed HTML payload against the same release native binary.
import {readFileSync} from "node:fs";
import {execFileSync} from "node:child_process";
import assert from "node:assert/strict";
const html=readFileSync("results/lab.html","utf8");
const bytes=Buffer.from(html.match(/atob\("([A-Za-z0-9+/=]+)"\)/)[1],"base64");
const mod=new WebAssembly.Module(bytes);
assert.deepEqual(WebAssembly.Module.imports(mod),[]);
const w=new WebAssembly.Instance(mod).exports;
const decode=p=>JSON.parse(new TextDecoder().decode(new Uint8Array(w.memory.buffer,p,w.out_len())));
const rows=[];
for(const [n,seed,pitch] of [[4,77,500],[8,118,760],[16,2041,640],[32,71,555],[64,71,555],[64,9,500],[64,33547,610],[64,4294967295,680]]){
  const s=performance.now();
  const data=decode(w.prepare(n,seed,pitch));
  const time=performance.now()-s;
  assert.equal(data.error,undefined);
  const xs=[0n,BigInt(data.mask),BigInt(data.greedy),(1n<<BigInt(n))-1n,1n<<BigInt(n-1)];
  const [native,...states]=execFileSync("target/release/crossing",[n,seed,pitch,"--plan",...xs].map(String),{maxBuffer:4*1024*1024,encoding:"utf8"}).trim().split("\n").map(s=>JSON.parse(s));
  assert.deepEqual(data,native);
  xs.forEach((x,i)=>{assert.deepEqual(decode(w.inspect(Number(x&4294967295n),Number(x>>32n))),states[i]);});
  rows.push({n,seed,pitch,native_plan_match:true,queries:xs.map(String),positions_scores_and_risks_match:true,one_prepare_ms:time});
}
assert.ok(decode(w.prepare(65,71,555)).error);
assert.ok(decode(w.inspect(0,0)).error);
console.log(JSON.stringify({node:process.version,wasm_bytes:bytes.length,host_imports:0,rows},null,2));
