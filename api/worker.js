import { DOMParser } from '@xmldom/xmldom';
import planner from '../planner.js';
import { handle } from './handler.js';
import docs from '../api-docs/index.html';

export default {
  async fetch(request, env) {
    const { pathname } = new URL(request.url);
    if (request.method === 'GET' && ['/', '/docs', '/docs/'].includes(pathname)) {
      return new Response(docs, { headers: { 'Content-Type': 'text/html; charset=utf-8' } });
    }
    return handle(request, planner, DOMParser, env.PLAN_LIMIT);
  },
};
