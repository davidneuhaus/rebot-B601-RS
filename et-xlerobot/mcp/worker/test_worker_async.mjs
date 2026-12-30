import assert from "node:assert/strict";
import { mock } from "node:test";
import { pathToFileURL } from "node:url";

const { EtBridgeRelay } = await import(process.argv[2] ? pathToFileURL(process.argv[2]).href : new URL("./src/index.js", import.meta.url).href);
mock.timers.enable({ apis: ["setTimeout", "Date"], now: 1000000 });

const store = new Map();
const state = { storage: {
  async put(k,v) { store.set(k, structuredClone(v)); },
  async get(k) { return structuredClone(store.get(k)); },
  async delete(k) { store.delete(k); },
}};
const relay = new EtBridgeRelay(state, {});
const sent = [];
relay.bridgeWs = { readyState: 1, send(raw) { sent.push(JSON.parse(raw)); } };
const parse = r => JSON.parse(r.content[0].text);
const flush = async () => { for (let i=0;i<30;i++) await Promise.resolve(); };
function resolve(msg, result) {
  const e = relay.pending.get(msg.id);
  assert.ok(e, "pending call must remain available");
  clearTimeout(e.timer);
  relay.pending.delete(msg.id);
  e.resolve({ok:true,result});
}

const list = await relay._handleRpcMessage({jsonrpc:"2.0",id:1,method:"tools/list"});
assert.ok(list.response.result.tools.some(t=>t.name==="et_navigation_status"));

// Short navigation keeps the original response.
let p = relay._forwardToolCall("et_go_home", {waypoint:"home"});
await flush();
resolve(sent.at(-1), {arrived:true});
assert.deepEqual(parse(await p), {arrived:true});

// Long navigation returns early, without stopping or resending.
p = relay._forwardToolCall("et_go_home", {waypoint:"home"});
await flush();
const drive = sent.at(-1);
mock.timers.tick(90000);
const early = await p;
assert.equal(early.isError,false);
const id=parse(early).navigation_id;
assert.equal(parse(early).status,"running");

const count=sent.length;
const duplicate=parse(await relay._forwardToolCall("et_go_home",{}));
assert.equal(duplicate.code,"NAVIGATION_BUSY");
assert.equal(sent.length,count);

mock.timers.tick(100000);
let poll=await relay._navigationStatus({navigation_id:id,wait_s:0});
assert.equal(parse(poll).status,"running");

// Stop is forwarded while navigation is running.
const stop=relay._forwardToolCall("et_stop",{});
await flush();
assert.equal(sent.at(-1).name,"et_stop");
resolve(sent.at(-1),{stopped:true});
await stop;

resolve(drive,{arrived:true,stopped_by:"arrived",elapsed_s:190});
await flush();
poll=await relay._navigationStatus({navigation_id:id,wait_s:0});
assert.equal(parse(poll).status,"completed");
assert.equal(parse(poll).result.arrived,true);

const restored=new EtBridgeRelay(state,{});
const saved=parse(await restored._navigationStatus({navigation_id:id,wait_s:0}));
assert.equal(saved.status,"completed");

// Disconnection is reported as failure.
p=relay._forwardToolCall("et_go_to",{target:"home"});
await flush();
mock.timers.tick(90000);
const id2=parse(await p).navigation_id;
relay._rejectAllPending("E.T. bridge disconnected during tool call");
await flush();
poll=await relay._navigationStatus({navigation_id:id2,wait_s:0});
assert.equal(parse(poll).status,"failed");
assert.equal(poll.isError,true);
console.log("MCP async navigation tests passed");
