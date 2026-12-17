import {defineConfig} from 'vite';
import react from '@vitejs/plugin-react';

// 现有工作台使用固定像素字号。仅转换本项目的字号，保留编辑器依赖的排版和几何尺寸。
const scaleFonts={
 postcssPlugin:'studio-font-scale',
 Declaration:{
  'font-size'(decl:import('postcss').Declaration){
   const file=decl.source?.input.file?.replaceAll('\\','/')||'';
   if(!file.includes('/src/')||file.includes('/node_modules/'))return;
   if(/^\d+(\.\d+)?px$/.test(decl.value)&&parseFloat(decl.value)>0){
    decl.value='calc('+decl.value+' * var(--ui-scale, 1))';
   }
  }
 }
};

export default defineConfig({plugins:[react()],css:{postcss:{plugins:[scaleFonts]}},server:{proxy:{'/api':'http://127.0.0.1:8765','/meshes':'http://127.0.0.1:8765','/ws':{target:'ws://127.0.0.1:8765',ws:true}}},build:{rollupOptions:{output:{manualChunks:{three:['three'],charts:['recharts'],editor:['@uiw/react-codemirror','@codemirror/lang-cpp']}}},chunkSizeWarningLimit:1200}});
