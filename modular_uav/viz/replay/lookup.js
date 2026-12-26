// What the pages share on which something is looked up, Settings and References: an index of groups that counts what is shown and says
// where you are, a search, and addresses that lead to one entry.
import { $, params, replaceUrl } from "./shared.js";

const plain = (t) => t.normalize("NFD").replace(/\p{M}/gu, "").toLowerCase();        // "saldana" finds Saldaña
// items: [{el, words, ...}]. groups: [{el, link, own: items}], the count is the link's last child. keep(item): shown, once it matches.
// reset(): back to where everything is shown. after(found, shown, searching): what else follows from it.
export function lookUp({ items, groups, none, keep = () => true, reset = () => {}, after = () => {} }) {
  const search = $("search");
  for (const s of items) s.words = plain(s.words);
  const show = () => {
    const text = search.value.trim(), q = plain(text).split(/\s+/).filter(Boolean), found = items.filter((s) => q.every((w) => s.words.includes(w))), shown = new Set(found.filter(keep));
    for (const s of items) s.el.hidden = !shown.has(s);
    for (const g of groups) { const n = g.own.filter((s) => shown.has(s)).length; g.el.hidden = g.link.hidden = !n; g.link.lastChild.textContent = n; }
    $("none")?.remove();
    if (!shown.size) $("list").insertAdjacentHTML("beforeend", `<div class="none" id="none"><p>${none}</p><button type="button" class="btn" id="clear">Show all</button></div>`);
    after(found, shown, q.length > 0);
    text ? params.set("q", text) : params.delete("q"); replaceUrl();
  };
  const all = () => { search.value = ""; reset(); show(); };
  const lead = () => {                                       // to what the address names
    const el = location.hash && $(decodeURIComponent(location.hash.slice(1))); if (!el) return;
    document.querySelector(".named")?.classList.remove("named");
    if (el.closest("[hidden]")) all();
    if (el.closest("details")) el.closest("details").open = true;
    if (!el.matches("section")) el.classList.add("named");
    el.scrollIntoView();
  };
  search.addEventListener("input", show);
  $("list").addEventListener("click", (e) => { if (e.target.id === "clear") all(); });
  addEventListener("hashchange", lead);
  addEventListener("keydown", (e) => {
    if (e.key === "/" && !e.target.closest("input, textarea")) { e.preventDefault(); search.focus(); }
    if (e.key === "Escape" && e.target === search) { search.value = ""; show(); }
  });
  search.value = params.get("q") ?? ""; show(); lead();
  const seen = new Set(), watch = new IntersectionObserver((list) => {
    for (const e of list) e.isIntersecting ? seen.add(e.target) : seen.delete(e.target);
    const now = groups.find((g) => seen.has(g.el)); for (const g of groups) g === now ? g.link.setAttribute("aria-current", "true") : g.link.removeAttribute("aria-current");
  }, { rootMargin: "-20% 0px -70% 0px" });
  for (const g of groups) watch.observe(g.el);
  return show;
}
