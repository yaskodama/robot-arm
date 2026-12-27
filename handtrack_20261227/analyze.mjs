import puppeteer from '/Users/kodamay/aipl_line_simulator/node_modules/puppeteer/lib/esm/puppeteer/puppeteer.js';
import fs from 'fs';
const b=await puppeteer.launch({headless:'new',executablePath:'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'});
const p=await b.newPage(); p.on('pageerror',e=>console.log('PAGEERR',e.message)); p.setDefaultTimeout(600000);
await p.goto('http://127.0.0.1:8808/analyze.html'); await p.waitForFunction(()=>window.ready);
const n=fs.readdirSync('f').length; const r=await p.evaluate(n=>window.run(n), n);
fs.writeFileSync('track.json', JSON.stringify(r)); console.log('frames',r.length,'with hand',r.filter(x=>x.hands.length).length,'two hands',r.filter(x=>x.hands.length>1).length); await b.close();
