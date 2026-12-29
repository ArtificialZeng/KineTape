import {readFileSync} from "node:fs";
import assert from "node:assert/strict";
const html=readFileSync("results/dispatch.html","utf8");
const table=Buffer.from(html.match(/table=decode\("([^"]+)"\)/)[1],"base64");
const binary=Buffer.from(html.match(/binary=decode\("([^"]+)"\)/)[1],"base64");
assert.deepEqual(table,readFileSync("edge/platoon.bin"));
const mod=new WebAssembly.Module(binary);
assert.deepEqual(WebAssembly.Module.imports(mod),[]);
const w=new WebAssembly.Instance(mod).exports,heap=w.__heap_base.value;if(w.memory.buffer.byteLength<heap+4288)w.memory.grow(1);
new Uint8Array(w.memory.buffer,heap,4016).set(table);
const v=new DataView(w.memory.buffer);
const rows=JSON.parse(readFileSync("results/dispatch.json","utf8")).records;
const pilot=JSON.parse(readFileSync("results/mujoco64.json","utf8"));
rows.unshift({advances_um:pilot.target_advances_um,native_dp_mask_hex:pilot.independent_dp_best_mask_hex,native_dp_integer_loss:pilot.independent_dp_loss});
for(const r of rows){
 r.advances_um.forEach((x,i)=>v.setInt32(heap+4016+i*4,x,true));
 w.plan64(heap,heap+4016,heap+4272);
 assert.equal(v.getBigUint64(heap+4272,true),BigInt(r.native_dp_mask_hex));
 assert.equal(v.getBigUint64(heap+4280,true),BigInt(r.native_dp_integer_loss));
}
console.log(JSON.stringify({runtime:process.version,profiles:rows.length,table_bytes:table.length,wasm_module_bytes:binary.length,host_imports:0,all_masks_and_costs_match:true},null,2));
