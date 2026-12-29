#pragma once

#include <WebServer.h>

inline void sendSaveResponse(WebServer& server, const String& message) {
  server.send(200, "text/html",
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<meta http-equiv='refresh' content='5;url=/'></head><body><p>" +
    message + "</p><p>Returning to the main page in 5 seconds. "
    "<a href='/'>Return now</a></p></body></html>");
}
