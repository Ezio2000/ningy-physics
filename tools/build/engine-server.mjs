import { createServer } from "node:http";
import { readFile, readdir } from "node:fs/promises";
import { once } from "node:events";
export async function serveEngine(code, modules = {}) {
  const imports = {};
  for (const name of await readdir("packages")) {
    const pkg = JSON.parse(await readFile("packages/" + name + "/package.json", "utf8"));
    for (const [sub, p] of Object.entries(pkg.exports))
      imports[pkg.name + (sub === "." ? "" : sub.slice(1))] =
        "/packages/" + name + "/" + p.import.slice(2);
  }
  const html =
    '<!doctype html><meta charset="utf-8"><body>pending<script type="importmap">' +
    JSON.stringify({ imports }) +
    '</script><script type="module">' +
    code +
    "</script>";
  const server = createServer(async (req, res) => {
    if (req.url === "/") {
      res.writeHead(200, { "content-type": "text/html" }).end(html);
      return;
    }
    const local =
      modules[req.url] ??
      (/^\/packages\/[a-z-]+\/dist\/(?:[a-z0-9-]+\/)*[a-z0-9-]+\.js$/.test(req.url)
        ? "." + req.url
        : undefined);
    if (!local) {
      res.writeHead(404).end();
      return;
    }
    try {
      const source = await readFile(local);
      res.writeHead(200, { "content-type": "text/javascript" }).end(source);
    } catch {
      res.writeHead(404).end();
    }
  });
  server.listen(0, "127.0.0.1");
  await once(server, "listening");
  return {
    url: "http://127.0.0.1:" + server.address().port,
    close: () => new Promise((r, j) => server.close((e) => (e ? j(e) : r()))),
  };
}
