// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

// Fork only: Renato's version's own bug report service (renatorgr/AgOpenWeb). The app's
// "Renato (this version)" send goes here. It opens the issue on the fork, as reports.js opens
// it on the official repository, but keeps the dump in a PRIVATE GitHub repository
// (DUMPS_REPO) as a release file, not in R2: R2 and Cloudflare Access ask for a payment
// method even on the free plan, a private repository does not, and Renato's Claude sessions
// read the dumps from there themselves. The fork's repository is public: the dump (an email,
// the fields' places, the logs) never goes on its issue, only a link that opens for the
// people the private repository lets in.
//
// One release a month (tag reports-YYYY-MM) holds that month's dumps, each named
// YYYY-MM-DD-<random>.zip; the file's label keeps who sent it (a hash of the connection,
// for the daily caps) and, once it is made, its issue. With GitHub down nothing is kept and
// the app sends the report again later (its outbox), so there is no cron and no storage
// to prune: GitHub does not limit a repository's release files in all.
//
// The fork's reports are often sent from a tractor with no time to type, so the title and
// description are not required here (reports.js asks for 15 and 40 characters); a way to
// reply (a GitHub username or an email in the dump) still is. Setup: README.md, "Renato's
// version". Config: wrangler.fork.toml.

import { publicSystemInfo } from './zip.js';
import { installationToken, createIssue, userExists, commitOnBranch } from './github.js';
import { cleanMeta, buildCommit } from './reports.js';

const API = 'https://api.github.com';
const UPLOADS = 'https://uploads.github.com';

const json = (status, body) => new Response(JSON.stringify(body), {
  status, headers: { 'Content-Type': 'application/json' },
});
const int = (v, d) => (Number.isFinite(Number(v)) && v !== '' && v != null ? Number(v) : d);
const hex = bytes => [...bytes].map(b => b.toString(16).padStart(2, '0')).join('');

export const UNKNOWN_BUILD = 'This build is not one of Renato\'s published versions (it has local changes, '
  + 'or its commit is not on GitHub). Save the report and send the zip to Renato another way.';
export const GITHUB_DOWN = 'GitHub did not take the report just now. It is sent again by itself later.';

// The dump as a zip, read in slices of the uploaded file (zip.js reads the whole of it from
// one array): the file is not copied, which keeps a 50 MB dump inside the free plan's
// 128 MB, and its bytes go to GitHub as they came.
const EOCD = 0x06054b50, CENTRAL = 0x02014b50, LOCAL = 0x04034b50;
const slice = async (file, from, to) => new Uint8Array(await file.slice(from, to).arrayBuffer());
const view = b => new DataView(b.buffer, b.byteOffset, b.byteLength);

/** The zip's central directory entries, or null when the file is not a readable zip. */
export async function zipEntries(file) {
  if (file.size < 22) return null;
  if (view(await slice(file, 0, 4)).getUint32(0, true) !== LOCAL) return null;
  const tailFrom = Math.max(0, file.size - 22 - 65535);
  const tail = await slice(file, tailFrom, file.size), t = view(tail);
  let eocd = -1;
  for (let i = tail.length - 22; i >= 0; i--) if (t.getUint32(i, true) === EOCD) { eocd = i; break; }
  if (eocd < 0) return null;
  const count = t.getUint16(eocd + 10, true), dirSize = t.getUint32(eocd + 12, true),
    dirAt = t.getUint32(eocd + 16, true);
  if (dirAt + dirSize > file.size) return null;
  const dir = await slice(file, dirAt, dirAt + dirSize), v = view(dir);
  const names = new TextDecoder(), out = [];
  for (let n = 0, p = 0; n < count; n++) {
    if (p + 46 > dir.length || v.getUint32(p, true) !== CENTRAL) return null;
    const nameLen = v.getUint16(p + 28, true), extraLen = v.getUint16(p + 30, true),
      commentLen = v.getUint16(p + 32, true);
    if (p + 46 + nameLen > dir.length) return null;
    out.push({
      name: names.decode(dir.subarray(p + 46, p + 46 + nameLen)),
      method: v.getUint16(p + 10, true),
      compressedSize: v.getUint32(p + 20, true),
      size: v.getUint32(p + 24, true),
      offset: v.getUint32(p + 42, true),
    });
    p += 46 + nameLen + extraLen + commentLen;
  }
  return out;
}

/** One entry's text, or null if it can't be read or is larger than maxBytes. */
export async function zipText(file, entry, maxBytes) {
  if (!entry || entry.size > maxBytes || entry.compressedSize > maxBytes) return null;
  const head = await slice(file, entry.offset, entry.offset + 30);
  if (head.length < 30 || view(head).getUint32(0, true) !== LOCAL) return null;
  const start = entry.offset + 30 + view(head).getUint16(26, true) + view(head).getUint16(28, true);
  const data = await slice(file, start, start + entry.compressedSize);
  if (data.length !== entry.compressedSize) return null;
  let bytes = data;
  if (entry.method === 8) {
    try {
      const stream = new Blob([data]).stream().pipeThrough(new DecompressionStream('deflate-raw'));
      bytes = new Uint8Array(await new Response(stream).arrayBuffer());
    } catch { return null; }
  } else if (entry.method !== 0) return null;
  return bytes.length > maxBytes ? null : new TextDecoder().decode(bytes);
}

const EMAIL = /^[^\s@]+@[^\s@]+\.[^\s@]+$/;

/** Why a report can't be taken as it is, or null: only a way to reply is needed. */
export function whatsMissing(meta, contact) {
  if (meta.githubInvalid) return 'Not a GitHub username.';
  const email = (contact || '').split(/\r?\n/)
    .some(l => EMAIL.test(l.replace(/^﻿/, '').replace(/^Email:\s*/i, '').trim()));
  if (!meta.github && !email) return 'Add a GitHub username or an email address so Renato can reply.';
  return null;
}

/** The issue's title: the one typed, else the start of the description, else when and where. */
export function titleFor(meta, now) {
  if (meta.title) return meta.title;
  const words = meta.description.split(/\r?\n/)[0].replace(/\s+/g, ' ').trim();
  if (words) return words.length > 80 ? words.slice(0, 79).replace(/\s+\S*$/, '') + '…' : words;
  const when = now.toISOString().slice(0, 16).replace('T', ' ');
  return `Bug report from ${meta.platform || 'the app'}, ${when} UTC`;
}

export function forkIssue(meta, sysInfo, dumpUrl, attachments, now) {
  const facts = [
    ...sysInfo,
    meta.platform ? `Platform: ${meta.platform}` : null,
    meta.language ? `Language: ${meta.language}` : null,
    attachments ? `Attachments: ${attachments} (in the dump)` : null,
    `Dump: ${dumpUrl} (private: opens only for Renato and the people he lets in)`,
  ].filter(Boolean);
  return {
    title: titleFor(meta, now),
    body: [
      meta.description || '*No description given.*',
      '',
      '---',
      '',
      ...facts.map(l => '- ' + l),
      '',
      meta.github ? `Sent from Renato's version of the app by @${meta.github}.` : 'Sent from Renato\'s version of the app.',
    ].join('\n'),
    labels: ['bug', 'auto-report'],
  };
}

async function gh(token, method, url, body, headers = {}) {
  const res = await fetch(url, {
    method,
    headers: {
      Accept: 'application/vnd.github+json',
      Authorization: 'Bearer ' + token,
      'X-GitHub-Api-Version': '2022-11-28',
      'User-Agent': 'agopenweb-fork-reports',
      ...(body && !(body instanceof Blob) ? { 'Content-Type': 'application/json' } : {}),
      ...headers,
    },
    body: body == null ? undefined : body instanceof Blob ? body : JSON.stringify(body),
  });
  if (!res.ok) {
    const e = new Error(`GitHub ${method} ${new URL(url).pathname}: ${res.status} ${(await res.text()).slice(0, 300)}`);
    e.status = res.status;
    throw e;
  }
  return res.status === 204 ? null : res.json();
}

/** This month's release in the dumps repository, made on the month's first report. */
export async function monthRelease(env, token, now) {
  const month = now.toISOString().slice(0, 7);
  const tag = `reports-${month}`;
  const repo = `${API}/repos/${env.DUMPS_REPO}/releases`;
  try { return await gh(token, 'GET', `${repo}/tags/${tag}`); }
  catch (e) { if (e.status !== 404) throw e; }
  try {
    return await gh(token, 'POST', repo, {
      tag_name: tag, name: `Bug reports ${month}`, prerelease: true,
      body: `Bug report dumps sent from Renato's version of AgOpenWeb in ${month}. `
        + 'Private: never attach one to a public issue.',
    });
  } catch (e) {
    // Two reports making the month's release at once: the other one made it.
    if (e.status === 422) return gh(token, 'GET', `${repo}/tags/${tag}`);
    throw e;
  }
}

async function releaseFiles(env, token, release) {
  const out = [];
  for (let page = 1; ; page++) {
    const batch = await gh(token, 'GET', `${API}/repos/${env.DUMPS_REPO}/releases/${release.id}/assets?per_page=100&page=${page}`);
    out.push(...batch);
    if (batch.length < 100) return out;
  }
}

async function report(request, env) {
  const ip = request.headers.get('CF-Connecting-IP') || 'unknown';
  if (env.RATE_LIMIT) {
    const { success } = await env.RATE_LIMIT.limit({ key: ip });
    if (!success) return json(429, { error: 'Too many reports; try again in a minute.' });
  }
  const maxBytes = int(env.MAX_BYTES, 50 * 1024 * 1024);
  if (int(request.headers.get('Content-Length'), 0) > maxBytes + 1024 * 1024)
    return json(413, { error: 'Report too large.' });

  let form;
  try { form = await request.formData(); } catch { return json(400, { error: 'Expected multipart form data.' }); }
  const meta = cleanMeta(form.get('meta'));
  const file = form.get('dump');
  if (!meta || !file || typeof file === 'string') return json(400, { error: 'Missing meta or dump.' });
  if (file.size > maxBytes) return json(413, { error: 'Report too large.' });

  const entries = await zipEntries(file);
  const sys = entries?.find(e => e.name === 'system_info.txt');
  const sysText = sys ? await zipText(file, sys, 64 * 1024) : null;
  if (sysText == null) return json(400, { error: 'Not an AgOpenWeb bug report.' });
  const sysInfo = publicSystemInfo(sysText);
  const contact = await zipText(file, entries.find(e => e.name === 'contact.txt'), 4 * 1024);
  const missing = whatsMissing(meta, contact || '');
  if (missing) return json(400, { error: missing });

  // As reports.js: a build we can check out, and a username that is someone. GitHub unable
  // to say does not block the report; a clear "no" does.
  const branches = (env.BUILD_BRANCHES || '').split(',').map(b => b.trim()).filter(Boolean);
  if (branches.length) {
    const build = sysInfo.find(l => l.startsWith('Build Info:'))?.slice('Build Info:'.length).trim() || meta.version;
    const commit = buildCommit(build);
    const known = commit != null
      && await commitOnBranch(env, commit, branches).catch(e => { console.error('build check', e.message); return true; });
    if (!known) { console.log('unknown build:', build); return json(403, { error: UNKNOWN_BUILD }); }
  }
  if (meta.github) {
    const known = await userExists(env, meta.github).catch(e => { console.error('user check', e.message); return true; });
    if (!known) return json(400, { error: `No GitHub user @${meta.github}.` });
  }

  const now = new Date();
  const day = now.toISOString().slice(0, 10);
  // Who sent it, as a hash only the service can make (the key is secret): IPv4 is too small
  // a space to hide behind a public salt. Kept in the private file's label, never on the issue.
  const who = hex(new Uint8Array(await crypto.subtle.digest('SHA-256',
    new TextEncoder().encode(ip + '|' + (env.GITHUB_APP_KEY || ''))))).slice(0, 16);

  let token, release, files;
  try {
    token = await installationToken(env);
    release = await monthRelease(env, token, now);
    files = await releaseFiles(env, token, release);
  } catch (e) { console.error('dumps repository', e.message); return json(503, { error: GITHUB_DOWN }); }
  const today = files.filter(f => f.name.startsWith(day + '-'));
  if (today.length >= int(env.DAILY_CAP, 30))
    return json(429, { error: 'The report service is full for today; the report is sent again tomorrow.' });
  if (today.filter(f => (f.label || '').endsWith('from ' + who)).length >= int(env.PER_IP_DAILY, 10))
    return json(429, { error: 'Too many reports from this connection today.' });

  const name = `${day}-${hex(crypto.getRandomValues(new Uint8Array(8)))}.zip`;
  const uploadUrl = `${UPLOADS}/repos/${env.DUMPS_REPO}/releases/${release.id}/assets`
    + `?name=${encodeURIComponent(name)}&label=${encodeURIComponent('from ' + who)}`;
  let asset;
  try {
    asset = await gh(token, 'POST', uploadUrl, file, { 'Content-Type': 'application/zip' });
  } catch (e) { console.error('upload', name, e.message); return json(503, { error: GITHUB_DOWN }); }

  const attachments = entries.filter(e => e.name.startsWith('attachments/') && !e.name.endsWith('/')).length;
  const issue = forkIssue(meta, sysInfo, asset.browser_download_url, attachments, now);
  let made;
  try {
    made = await createIssue(env, issue);
  } catch (e) {
    // No issue, no dump: the app keeps the report and sends it again (its outbox), so
    // nothing waits here to be opened later.
    console.error('issue for', name, e.message);
    await gh(token, 'DELETE', `${API}/repos/${env.DUMPS_REPO}/releases/assets/${asset.id}`)
      .catch(d => console.error('delete', name, d.message));
    return json(503, { error: GITHUB_DOWN });
  }
  await gh(token, 'PATCH', `${API}/repos/${env.DUMPS_REPO}/releases/assets/${asset.id}`,
    { name, label: `issue #${made.number}, from ${who}` }).catch(e => console.error('label', name, e.message));
  return json(201, { issue: made.number, url: made.html_url });
}

export default {
  async fetch(request, env) {
    const { pathname } = new URL(request.url);
    if (pathname === '/v1/reports' && request.method === 'POST') return report(request, env);
    if (pathname === '/v1/health') return json(200, { ok: true });
    return json(404, { error: 'Not found.' });
  },
};
