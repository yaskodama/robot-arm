import puppeteer from '/Users/kodamay/aipl_line_simulator/node_modules/puppeteer/lib/esm/puppeteer/puppeteer.js';
import fs from 'fs';
const [,, poses, dur, outdir] = process.argv; fs.mkdirSync(outdir, {recursive: true});
const b=await puppeteer.launch({headless:'new',executablePath:'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
const p=await b.newPage(); await p.setViewport({width:1500,height:900}); p.on('pageerror',e=>console.log('PAGEERR',e.message));
await p.goto('http://127.0.0.1:8810/live_cg2.html'); await p.waitForFunction(()=>window.__L,{timeout:60000});
console.log('records', await p.evaluate(u=>__L.load(u), poses));
const SP=+(process.argv[5]||1), N=Math.round(+dur*15/SP);
for(let i=0;i<N;i++){ const d=await p.evaluate(t=>{ __L.at(t); return __L.render('cam'); }, i*SP/15); fs.writeFileSync(`${outdir}/${String(i).padStart(4,'0')}.png`, Buffer.from(d.split(',')[1],'base64')); }
console.log('frames',N); await b.close();
