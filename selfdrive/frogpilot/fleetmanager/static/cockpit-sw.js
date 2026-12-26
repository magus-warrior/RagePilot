// Never cache telemetry, controls or reboot requests. Only handle cockpit navigation.
self.addEventListener('fetch', event => {
  if (event.request.mode !== 'navigate' || new URL(event.request.url).pathname !== '/') return;
  event.respondWith(fetch(event.request).catch(() => new Response(
    '<meta name="viewport" content="width=device-width"><title>RagePilot offline</title>'+
    '<body style="background:#080c16;color:white;font:18px system-ui;padding:8vw"><h1>RagePilot offline</h1>'+
    '<p>Reconnect to the comma’s Wi-Fi. If its address changed, reopen Cockpit from the new address.</p>'+
    '<a style="color:#69eaff" href="/">Reconnect</a></body>',
    {headers:{'Content-Type':'text/html; charset=utf-8','Cache-Control':'no-store'}})));
});
