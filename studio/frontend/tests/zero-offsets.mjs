import test from 'node:test'
import assert from 'node:assert/strict'
import { offsetTarget, offsetRange, parseOffset } from '../src/lib/zero-offsets.ts'
import { startZeroCalibration } from '../src/lib/commissioning.ts'
test('zero offset drafts map through fixed anchors without rounding or accumulation', () => {
  const joint={ id:34,start_ticks:2000,hardware_offset:-1900,initial_offset:-1948,candidate_offset:-1948,target_ticks:2000 }
  assert.equal(offsetTarget(joint,-1848),2100)
  assert.equal(offsetTarget({...joint,candidate_offset:-1848,target_ticks:2100},-1848),2100)
  assert.equal(offsetTarget(joint,-1948),2000)
  assert.deepEqual(offsetRange(joint),[-3948,147])
  for(const x of [-4096,4096,1.5,NaN,148]) assert.throws(()=>offsetTarget(joint,x))
  assert.ok(Number.isNaN(parseOffset('-')))
  assert.ok(Number.isNaN(parseOffset('')))
  assert.equal(parseOffset('-1948'),-1948)
})
test('starting zero adjustment prepares the offset editor without entering follow',async()=>{
  const calls=[]
  await startZeroCalibration(async(op,fields)=>{calls.push([op,fields]);return {}},null)
  assert.deepEqual(calls,[['enter',undefined],['zero_offsets_prepare',undefined]])
})

test('live slider serializes writes and coalesces obsolete targets', async () => {
  const { offsetSender } = await import('../src/lib/offset-sender.ts')
  const calls=[], gates=[], states=[], errors=[]
  const sender=offsetSender((id,offset)=>{calls.push([id,offset]);return new Promise(resolve=>gates.push(resolve))},v=>states.push(v),e=>errors.push(e))
  sender.push(20,1); sender.push(20,2); sender.push(20,3); sender.push(21,5)
  assert.deepEqual(calls,[[20,1]])
  gates.shift()(); await new Promise(r=>setTimeout(r,70))
  assert.deepEqual(calls,[[20,1],[20,3]])
  gates.shift()(); await new Promise(r=>setTimeout(r,70))
  assert.deepEqual(calls,[[20,1],[20,3],[21,5]])
  gates.shift()(); await new Promise(r=>setTimeout(r,0))
  assert.deepEqual(states,[true,false]); assert.deepEqual(errors,[])
  sender.close(); sender.push(20,9); assert.equal(calls.length,3)
})

test('debug action queue accepts other buttons in order and continues after failure', async () => {
  const { requestQueue }=await import('../src/lib/request-queue.ts')
  const q=requestQueue(), calls=[]
  let release
  const a=q.enqueue(async()=>{calls.push('a'); await new Promise(r=>release=r); throw Error('a failed')})
  const rejected=assert.rejects(a,/a failed/)
  const b=q.enqueue(async()=>{calls.push('b');return 2})
  const c=q.enqueue(async()=>{calls.push('c');return 3})
  await new Promise(r=>setTimeout(r,0)); assert.deepEqual(calls,['a'])
  release(); await rejected
  assert.equal(await b,2);assert.equal(await c,3);assert.deepEqual(calls,['a','b','c'])
  q.close(); await assert.rejects(q.enqueue(async()=>4),/已关闭/)
})

test('a failed servo preview does not discard another servo and pending is tracked per id',async()=>{
 const {offsetSender}=await import('../src/lib/offset-sender.ts')
 const calls=[],errors=[];let fail
 const sender=offsetSender(async(id,value)=>{calls.push([id,value]);if(id===20)await new Promise((_,reject)=>fail=reject)},()=>{},e=>errors.push(e))
 sender.push(20,1);sender.push(21,2)
 assert.equal(sender.pendingFor(20),true);assert.equal(sender.pendingFor(22),false)
 fail(Error('servo20'));await new Promise(r=>setTimeout(r,80))
 assert.deepEqual(calls,[[20,1],[21,2]]);assert.equal(errors.length,1)
 assert.equal(sender.pendingFor(21),false)
})
