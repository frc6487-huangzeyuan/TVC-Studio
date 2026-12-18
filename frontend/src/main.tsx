import React from 'react';import ReactDOM from 'react-dom/client';import App from './App';import './style.css';import './parameters.css';
import './workspace.css';
import './light.css';

import './accent.css';
import './settings.css';
import './bench.css';
ReactDOM.createRoot(document.getElementById('root')!).render(<React.StrictMode><App/></React.StrictMode>);

if (import.meta.env.PROD && location.origin === 'http://127.0.0.1:18768' && 'serviceWorker' in navigator) {
  navigator.serviceWorker.register('/offline.js').catch(console.warn);
}
