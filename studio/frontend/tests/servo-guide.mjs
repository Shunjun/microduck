import test from 'node:test'
import assert from 'node:assert/strict'
import { build, buildSync } from 'esbuild'
const bundled=buildSync({entryPoints:['src/lib/servo-guide.ts'],bundle:true,write:false,format:'esm',platform:'node'})
const {guideJoint,saveGuideJoints,fineTuneBase}=await import('data:text/javascript;base64,'+Buffer.from(bundled.outputFiles[0].text).toString('base64'))
const ids = [20,21,22,23,24,30,31,32,33,34,10,11,12,13,14]
const state = {active:true,reference:Array(15).fill(0),reference_ticks:Array(15).fill(2048),joint_calibrated:Array(15).fill(false),settings:ids.map(id=>({id,zero_ticks:2048,offset_ticks:100,direction:null,min_ticks:null,max_ticks:null}))}
test('all joints have normal installation and usable simulation limits without individual confirmation',()=>{
 for(let i=0;i<15;i++) {const j=guideJoint(state,i,'feetech1910',{});assert.equal(j.installation,1);assert.equal(j.sign,-1);assert.ok(j.valid);assert.ok(j.minTicks<2048&&j.maxTicks>2048)}
})
test('saved installation and limits survive reopening; partial input never becomes a zero',()=>{
 const saved=structuredClone(state);saved.joint_calibrated[0]=true;Object.assign(saved.settings[0],{direction:1,min_ticks:1900,max_ticks:2300})
 const j=guideJoint(saved,0,'feetech1910',{});assert.equal(j.installation,-1);assert.equal(j.minTicks,1900);assert.equal(j.maxTicks,2300)
 assert.equal(guideJoint(state,0,'feetech1910',{20:{limits:['-','30']}}).valid,false)
})
test('one Next stages all defaults without zero edits, movement or per-joint confirmation',async()=>{
 const calls=[];await saveGuideJoints(state,'feetech1910',{},async(op,p)=>{calls.push([op,p]);return state})
 assert.equal(calls.length,15);assert.ok(calls.every(([op,p])=>op==='joint_calibration'&&p.direction===-1&&p.mirror===false))
 assert.deepEqual(calls.map(([,p])=>p.id),ids)
 await assert.rejects(saveGuideJoints(state,'feetech1910',{20:{limits:['40','30']}},async()=>assert.fail('must validate all before staging')),/限位/)
})

test('unconfirmed stale settings do not override the requested normal/preset defaults',()=>{
 const stale=structuredClone(state);Object.assign(stale.settings[0],{direction:1,min_ticks:2000,max_ticks:2100})
 const j=guideJoint(stale,0,'feetech1910',{});assert.equal(j.installation,1);assert.deepEqual(j.angles,[-25,30])
})

test('top selector switches servos with one information/control panel and position/offset sliders',async()=>{
 const {mkdtempSync,rmSync}=await import('node:fs')
 const {resolve}=await import('node:path')
 const {pathToFileURL}=await import('node:url')
 const {createElement}=await import('react')
 const {renderToStaticMarkup}=await import('react-dom/server')
 const directory=mkdtempSync(resolve('.servo-guide-test-'))
 try {
  const output=resolve(directory,'component.mjs')
  await build({stdin:{contents:"export {JointGuide} from './src/components/JointGuide'; export {FeedbackProvider} from './src/components/StudioUI'",resolveDir:resolve('.')},outfile:output,bundle:true,platform:'node',format:'esm',jsx:'automatic',packages:'external',alias:{'@':resolve('src')},plugins:[{name:'pose-test',setup(build){build.onResolve({filter:/\/PoseView$/},()=>({path:'pose',namespace:'test'}));build.onLoad({filter:/.*/,namespace:'test'},()=>({contents:'export function PoseView(){return null}'}))}}],logLevel:'silent'})
  const {JointGuide,FeedbackProvider}=await import(pathToFileURL(output).href)
  const device={...state,calibration_required:true,names:ids.map(String),joint_states:ids.map(id=>({id,mode:'off',output_ceiling:1000})),readings:ids.map(id=>({id,ticks:2048,offset_ticks:100,p:6,voltage:7.4,temperature:25,load_raw:0,error:null,torque:false}))}
  const html=renderToStaticMarkup(createElement(FeedbackProvider,null,createElement(JointGuide,{session:{state:device,fresh:true,run:async()=>device},driver:'feetech1910',actions:createElement('button',null,'保存设置')})))
  assert.equal((html.match(/data-slot="slider"/g)??[]).length,2)
  assert.equal((html.match(/>舵机信息<\/h4>/g)??[]).length,1)
  assert.equal((html.match(/>参数设置<\/h4>/g)??[]).length,1)
  assert.equal((html.match(/>零位偏移<\/dt>/g)??[]).length,1)
  assert.ok(html.indexOf('舵机信息</h4>') < html.indexOf('位置预览'))
  assert.ok(html.indexOf('位置预览') < html.indexOf('参数设置</h4>'))
  assert.ok(html.indexOf('参数设置</h4>') < html.indexOf('输出上限'))
  assert.ok(html.indexOf('输出上限') < html.indexOf('保存设置'))
  assert.ok(html.includes('零位偏移（刻度）'))
  const offsetInput=html.match(/<input[^>]*id="offset-\d+"[^>]*>/)?.[0]
  assert.ok(offsetInput)
  assert.ok(!/\sdisabled(?:=|\s|>)/.test(offsetInput), 'unloaded zero offset remains editable')
  assert.ok(html.includes('选择舵机'))
  assert.ok(html.includes('data-slot="select-trigger"'))
  assert.ok(!html.includes('暂存本关节'))
  assert.ok(!html.includes('关节读数'))
 }finally{rmSync(directory,{recursive:true,force:true})}
})

test('zero fine tuning uses the commanded goal and a fixed offset baseline without accumulation',async()=>{
 const {fineTuneTarget}=await import('data:text/javascript;base64,'+Buffer.from(buildSync({entryPoints:['src/lib/servo-guide.ts'],bundle:true,write:false,format:'esm',platform:'node'}).outputFiles[0].text).toString('base64'))
 assert.equal(fineTuneTarget(2400,100,120),2420)
 assert.equal(fineTuneTarget(2400,100,120),2420)
 assert.equal(fineTuneTarget(2400,100,80),2380)
 assert.throws(()=>fineTuneTarget(4090,100,120),/范围/)
})

test('fine tuning anchors to the current command instead of lagging feedback',()=>{
 const device={...state,joint_states:[{id:20,mode:'hold',target_ticks:2400}],readings:[{id:20,ticks:2300,offset_ticks:100}]}
 assert.equal(fineTuneBase(device,20),2400)
 const draft={offset:'120',previewBase:2400,previewGoal:2420}
 assert.equal(fineTuneBase(device,20,draft,true),2400)
 assert.equal(fineTuneBase({...device,joint_states:[{id:20,mode:'moving',target_ticks:2400}]},20,draft),2400)
 assert.equal(fineTuneBase({...device,joint_states:[{id:20,mode:'hold',target_ticks:2420}]},20,draft),2400)
 assert.equal(fineTuneBase({...device,joint_states:[{id:20,mode:'hold',target_ticks:2520}]},20,draft),2500)
})

test('output and zero edits are saved together; untouched initialized servos are not rewritten',async()=>{
 const device={...structuredClone(state),calibration_required:false,joint_calibrated:Array(15).fill(true),joint_states:ids.map(id=>({id,mode:'hold',output_ceiling:1000})),readings:ids.map(id=>({id,ticks:2048,offset_ticks:100}))}
 for(let i=0;i<15;i++) {const j=guideJoint(device,i,'feetech1910',{});Object.assign(device.settings[i],{direction:-1,min_ticks:j.minTicks,max_ticks:j.maxTicks})}
 const calls=[]
 await saveGuideJoints(device,'feetech1910',{20:{offset:'120',output:'60'}},async(op,p)=>{calls.push([op,p]);return device})
 assert.equal(calls.length,1)
 assert.equal(calls[0][0],'joint_adjustment')
 assert.equal(calls[0][1].offset,120)
 assert.equal(calls[0][1].expected_offset,100)
 assert.equal(calls[0][1].output_limit,600)
 await assert.rejects(saveGuideJoints(device,'feetech1910',{20:{output:'101'}},async()=>assert.fail('validate before staging')),/输出上限/)
})

test('unloaded zero edits change the draft without creating a motion request',async()=>{
 const bundled=buildSync({entryPoints:['src/lib/servo-guide.ts'],bundle:true,write:false,format:'esm',platform:'node'})
 const {fineTunePreview}=await import('data:text/javascript;base64,'+Buffer.from(bundled.outputFiles[0].text).toString('base64'))
 const device={...state,joint_states:[{id:20,mode:'off',target_ticks:null}],readings:[{id:20,ticks:2300,offset_ticks:100}]}
 const edit=fineTunePreview(device,20,{},120)
 assert.equal(edit.target,null)
 assert.equal(edit.draft.offset,'120')
 const held={...device,joint_states:[{id:20,mode:'hold',target_ticks:2300}]}
 const next=fineTunePreview(held,20,edit.draft,130)
 assert.equal(next.target,2330)
 assert.equal(next.draft.previewBase,2300)
})

test('preview bounds may exclude zero while saving calibration still validates the reference',()=>{
 const j=guideJoint(state,0,'feetech1910',{20:{limits:['10','30']}})
 assert.equal(j.previewValid,true)
 assert.equal(j.valid,false)
})

test('saving one selected servo ignores other drafts and leaves initialization defaults untouched',async()=>{
 const calls=[]
 const drafts={20:{output:'60'},21:{limits:['-','30']}}
 const saved=await saveGuideJoints(state,'feetech1910',drafts,async(op,p)=>{calls.push([op,p]);return state},20)
 assert.equal(saved,state)
 assert.deepEqual(calls.map(([,p])=>p.id),[20])
 await assert.rejects(saveGuideJoints(state,'feetech1910',drafts,async()=>assert.fail('bulk save validates every joint')),/限位/)
})

test('reset discards only the current draft and undoes its zero preview without changing other drafts',async()=>{
 const bundled=buildSync({entryPoints:['src/lib/servo-guide.ts'],bundle:true,write:false,format:'esm',platform:'node'})
 const {resetGuideJoint}=await import('data:text/javascript;base64,'+Buffer.from(bundled.outputFiles[0].text).toString('base64'))
 const device={...state,joint_states:[{id:20,mode:'hold',target_ticks:2420}],readings:[{id:20,ticks:2418,offset_ticks:100}]}
 const drafts={20:{offset:'120',output:'60',previewBase:2400,previewGoal:2420,previewApplied:true},21:{installation:-1}}
 const reset=resetGuideJoint(device,drafts,20)
 assert.equal(reset.target,2400)
 assert.equal(reset.drafts[20],undefined)
 assert.equal(reset.drafts[21],drafts[21])
 assert.equal(drafts[20].offset,'120','do not mutate the original drafts')
 assert.equal(resetGuideJoint({...device,joint_states:[{id:20,mode:'off',target_ticks:null}]},drafts,20).target,null)
})
