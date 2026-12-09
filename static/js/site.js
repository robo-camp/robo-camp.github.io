/* CAMP project page: video loading, scrollers, nav, lightbox. No dependencies. */
(function () {
  'use strict';
  document.documentElement.classList.add('js');

  var ICON_EXPAND = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M14 4h6v6M10 20H4v-6M20 4l-7 7M4 20l7-7"/></svg>';

  function ready(fn) {
    if (document.readyState !== 'loading') fn();
    else document.addEventListener('DOMContentLoaded', fn);
  }

  ready(function () {
    var vids = Array.prototype.slice.call(document.querySelectorAll('video.cmp-video'));
    function play(v) { var p = v.play(); if (p && p.catch) p.catch(function () {}); }

    /* ---------- spinner + keep-playing ---------- */
    vids.forEach(function (v) {
      var host = v.parentNode;
      var sp = document.createElement('div');
      sp.className = 'cmp-spinner is-hidden';
      host.appendChild(sp);
      var show = function () { if (v.dataset.active === '1') sp.classList.remove('is-hidden'); };
      var hide = function () { sp.classList.add('is-hidden'); };
      v.addEventListener('playing', hide);
      v.addEventListener('waiting', show);
      v.addEventListener('stalled', show);
      v.addEventListener('loadstart', show);
      v.addEventListener('canplay', function () { if (v.dataset.active === '1') play(v); });
      v.addEventListener('pause', function () { if (v.dataset.active === '1' && !v.ended && !v.dataset.held) play(v); });

      /* expand-to-lightbox button */
      var btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'vid-expand';
      btn.setAttribute('aria-label', 'Open video larger');
      btn.innerHTML = ICON_EXPAND;
      btn.addEventListener('click', function (e) {
        e.stopPropagation();
        var label = v.getAttribute('data-title') || '';
        openLightbox({ video: v.currentSrc || v.querySelector('source').src, poster: v.poster, time: v.currentTime, caption: label });
      });
      host.appendChild(btn);

      /* touch screens have no hover controls: tapping a real-robot clip opens it larger */
      if (host.classList.contains('method-media')) {
        host.addEventListener('click', function (e) {
          if (window.matchMedia('(hover: hover)').matches || e.target.closest('.seek-wrap')) return;
          btn.click();
        });
      }
    });

    /* ---------- lazy play near the viewport, pause when far ---------- */
    if ('IntersectionObserver' in window) {
      var io = new IntersectionObserver(function (entries) {
        entries.forEach(function (e) {
          var v = e.target;
          if (e.isIntersecting) {
            v.dataset.active = '1';
            if (v.preload !== 'auto') v.preload = 'auto';
            play(v);
          } else {
            v.dataset.active = '0';
            v.pause();
          }
        });
      }, { rootMargin: '500px 400px 500px 400px', threshold: 0.01 });
      vids.forEach(function (v) { io.observe(v); });
    } else {
      vids.forEach(function (v) { v.dataset.active = '1'; v.preload = 'auto'; play(v); });
    }
    document.addEventListener('visibilitychange', function () {
      if (!document.hidden) vids.forEach(function (v) { if (v.dataset.active === '1') play(v); });
    });

    /* ---------- per-clip seek bar on the real-robot videos ---------- */
    document.querySelectorAll('#real-robot video.cmp-video').forEach(function (v) {
      var wrap = document.createElement('div');
      wrap.className = 'seek-wrap';
      var seek = document.createElement('input');
      seek.type = 'range'; seek.min = 0; seek.max = 1000; seek.value = 0; seek.step = 1;
      seek.className = 'seek-slider';
      seek.setAttribute('aria-label', 'Seek');
      wrap.appendChild(seek);
      v.parentNode.appendChild(wrap);
      var dragging = false;
      function paint() { seek.style.setProperty('--p', (seek.value / 10) + '%'); }
      v.addEventListener('timeupdate', function () {
        if (!dragging && v.duration) { seek.value = Math.round((v.currentTime / v.duration) * 1000); paint(); }
      });
      function seekTo() { if (v.duration) v.currentTime = (seek.value / 1000) * v.duration; paint(); }
      seek.addEventListener('input', function () { dragging = true; seekTo(); });
      ['change', 'mouseup', 'touchend'].forEach(function (ev) { seek.addEventListener(ev, function () { dragging = false; }); });
    });

    /* ---------- horizontal scrollers ---------- */
    document.querySelectorAll('.bench-scroller').forEach(function (scroller) {
      var track = scroller.querySelector('.bench-track');
      var prev = scroller.querySelector('.bench-prev');
      var next = scroller.querySelector('.bench-next');
      var bar = scroller.nextElementSibling && scroller.nextElementSibling.classList.contains('bench-progress')
        ? scroller.nextElementSibling.querySelector('span') : null;
      if (!track) return;
      function step() {
        var it = track.querySelector('.bench-item');
        var w = it ? it.getBoundingClientRect().width + 16 : 260;
        return Math.max(w, Math.floor(track.clientWidth / w) * w);
      }
      function update() {
        var max = track.scrollWidth - track.clientWidth;
        var overflow = max > 2;
        scroller.classList.toggle('no-overflow', !overflow);
        scroller.classList.toggle('at-start', track.scrollLeft <= 2);
        scroller.classList.toggle('at-end', track.scrollLeft >= max - 2);
        if (prev) prev.disabled = track.scrollLeft <= 2;
        if (next) next.disabled = track.scrollLeft >= max - 2;
        if (bar && overflow) {
          var frac = track.clientWidth / track.scrollWidth;
          bar.style.width = (frac * 100) + '%';
          bar.style.transform = 'translateX(' + ((track.scrollLeft / max) * (1 / frac - 1) * 100) + '%)';
        }
      }
      if (prev) prev.addEventListener('click', function () { track.scrollBy({ left: -step(), behavior: 'smooth' }); });
      if (next) next.addEventListener('click', function () { track.scrollBy({ left: step(), behavior: 'smooth' }); });
      track.addEventListener('scroll', update, { passive: true });
      window.addEventListener('resize', update);
      update();
    });

    /* ---------- benchmark cards: tap / keyboard to open on devices without hover ---------- */
    document.querySelectorAll('.bench-item').forEach(function (card) {
      card.addEventListener('click', function (e) {
        if (e.target.closest('.vid-expand')) return;
        if (window.matchMedia('(hover: hover)').matches) return;
        card.classList.toggle('is-open');
      });
      card.addEventListener('keydown', function (e) {
        if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); card.classList.toggle('is-open'); }
      });
    });

    /* ---------- top bar state + active section ---------- */
    var topbar = document.getElementById('topbar');
    function onScroll() { if (topbar) topbar.classList.toggle('is-scrolled', window.scrollY > 8); }
    window.addEventListener('scroll', onScroll, { passive: true });
    onScroll();

    var links = Array.prototype.slice.call(document.querySelectorAll('.topnav a[href^="#"]'));
    var map = {};
    links.forEach(function (a) { map[a.getAttribute('href').slice(1)] = a; });
    if ('IntersectionObserver' in window && links.length) {
      var current = null;
      var sio = new IntersectionObserver(function (entries) {
        entries.forEach(function (e) {
          if (e.isIntersecting) {
            if (current) current.classList.remove('is-active');
            current = map[e.target.id];
            if (current) {
              current.classList.add('is-active');
              var nav = current.parentNode;
              if (nav.scrollWidth > nav.clientWidth) nav.scrollTo({ left: current.offsetLeft - 40, behavior: 'smooth' });
            }
          }
        });
      }, { rootMargin: '-45% 0px -50% 0px' });
      Object.keys(map).forEach(function (id) { var el = document.getElementById(id); if (el) sio.observe(el); });
    }

    /* ---------- reveal on scroll ---------- */
    var reveals = document.querySelectorAll('.reveal');
    if ('IntersectionObserver' in window) {
      var rio = new IntersectionObserver(function (entries) {
        entries.forEach(function (e) { if (e.isIntersecting) { e.target.classList.add('is-in'); rio.unobserve(e.target); } });
      }, { rootMargin: '0px 0px -8% 0px', threshold: 0.05 });
      reveals.forEach(function (el) { rio.observe(el); });
    } else {
      reveals.forEach(function (el) { el.classList.add('is-in'); });
    }

    /* ---------- lightbox (teaser figure + any clip) ---------- */
    var lb = document.createElement('div');
    lb.className = 'lightbox';
    lb.setAttribute('role', 'dialog');
    lb.setAttribute('aria-modal', 'true');
    lb.setAttribute('aria-label', 'Enlarged view');
    lb.innerHTML = '<div class="lightbox-stage"></div>' +
      '<button class="lightbox-close" type="button" aria-label="Close"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"><path d="M6 6l12 12M18 6L6 18"/></svg></button>' +
      '<div class="lightbox-cap"></div>';
    document.body.appendChild(lb);
    var stage = lb.querySelector('.lightbox-stage');
    var cap = lb.querySelector('.lightbox-cap');
    var lastFocus = null;

    function openLightbox(opts) {
      lastFocus = document.activeElement;
      stage.innerHTML = '';
      lb.classList.toggle('is-image', !!opts.image);
      lb.classList.remove('is-zoomed');
      if (opts.image) {
        var img = new Image();
        img.alt = opts.alt || '';
        img.src = opts.preview || opts.image;          /* show the already-loaded copy at once */
        if (opts.preview && opts.preview !== opts.image) {
          var full = new Image();
          full.onload = function () { img.src = opts.image; };
          full.src = opts.image;
        }
        img.addEventListener('click', function (e) {
          e.stopPropagation();
          var r = img.getBoundingClientRect();
          var fx = (e.clientX - r.left) / r.width, fy = (e.clientY - r.top) / r.height;
          var zoomed = lb.classList.toggle('is-zoomed');
          if (zoomed) {                                   /* keep the clicked point in view */
            requestAnimationFrame(function () {
              stage.scrollLeft = fx * stage.scrollWidth - stage.clientWidth / 2;
              stage.scrollTop = fy * stage.scrollHeight - stage.clientHeight / 2;
            });
          }
          cap.textContent = zoomed ? 'Scroll to pan · click to fit · Esc to close' : 'Click to zoom · Esc to close';
        });
        stage.appendChild(img);
        cap.textContent = opts.caption || 'Click to zoom · Esc to close';
      } else {
        var vid = document.createElement('video');
        vid.src = opts.video; vid.poster = opts.poster || '';
        vid.muted = true; vid.loop = true; vid.controls = true; vid.playsInline = true; vid.autoplay = true;
        vid.addEventListener('loadedmetadata', function () { if (opts.time) vid.currentTime = opts.time; });
        stage.appendChild(vid);
        cap.textContent = opts.caption || '';
      }
      lb.classList.add('is-open');
      document.body.classList.add('no-scroll');
      lb.querySelector('.lightbox-close').focus();
    }
    function closeLightbox() {
      lb.classList.remove('is-open');
      document.body.classList.remove('no-scroll');
      setTimeout(function () { if (!lb.classList.contains('is-open')) stage.innerHTML = ''; }, 260);
      if (lastFocus && lastFocus.focus) lastFocus.focus();
    }
    lb.addEventListener('click', function (e) { if (e.target === lb || e.target.closest('.lightbox-close')) closeLightbox(); });
    document.addEventListener('keydown', function (e) { if (e.key === 'Escape' && lb.classList.contains('is-open')) closeLightbox(); });

    document.querySelectorAll('[data-zoom]').forEach(function (el) {
      el.addEventListener('click', function () {
        var im = el.querySelector('img');
        openLightbox({ image: el.getAttribute('data-zoom'), preview: im ? (im.currentSrc || im.src) : null, alt: el.getAttribute('data-alt') || '' });
      });
    });
  });
})();
