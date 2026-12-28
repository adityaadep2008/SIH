/**
 * ==============================================================================
 * AM-CORD AI | Centralized Theme Manager
 * Single source of truth for application-wide Dark & Light mode.
 * - Reads saved preference from localStorage ('amcord-theme')
 * - Falls back to OS prefers-color-scheme on first visit
 * - Sets root [data-theme="dark" | "light"] with zero reload or state reset
 * - Notifies subscribers (including Babylon.js Warehouse3D & 2D canvases)
 * ==============================================================================
 */
(function () {
  'use strict';

  const STORAGE_KEY = 'amcord-theme';
  const VALID_THEMES = new Set(['dark', 'light']);
  const listeners = new Set();

  function detectInitialTheme() {
    try {
      const saved = window.localStorage.getItem(STORAGE_KEY);
      if (saved && VALID_THEMES.has(saved)) return saved;
    } catch (_) {
      // Ignore storage access errors in private/restricted contexts
    }
    try {
      if (window.matchMedia && window.matchMedia('(prefers-color-scheme: light)').matches) {
        return 'light';
      }
    } catch (_) {}
    return 'dark';
  }

  let currentTheme =
    (document.documentElement && VALID_THEMES.has(document.documentElement.getAttribute('data-theme')))
      ? document.documentElement.getAttribute('data-theme')
      : detectInitialTheme();

  function syncToggleButtons(theme) {
    document.querySelectorAll('[data-theme-toggle]').forEach(btn => {
      const isLight = theme === 'light';
      btn.setAttribute('aria-pressed', isLight ? 'true' : 'false');
      btn.setAttribute('aria-label', isLight ? 'Switch to Dark Mode' : 'Switch to Light Mode');
      btn.title = isLight ? 'Switch to Dark Mode' : 'Switch to Light Mode';
      const icon = btn.querySelector('.theme-toggle-icon');
      const label = btn.querySelector('.theme-toggle-label');
      if (icon) {
        icon.className = isLight ? 'fa-solid fa-moon theme-toggle-icon' : 'fa-solid fa-sun theme-toggle-icon';
      }
      if (label) {
        label.textContent = isLight ? 'Dark' : 'Light';
      }
    });
  }

  function applyTheme(theme, persist = true) {
    const next = VALID_THEMES.has(theme) ? theme : 'dark';
    currentTheme = next;
    document.documentElement.setAttribute('data-theme', next);
    document.documentElement.style.colorScheme = next;

    if (persist) {
      try {
        window.localStorage.setItem(STORAGE_KEY, next);
      } catch (_) {}
    }

    syncToggleButtons(next);

    // Notify Babylon.js 3D warehouse & any registered listeners
    if (window.Warehouse3D && typeof window.Warehouse3D.applyTheme === 'function') {
      try {
        window.Warehouse3D.applyTheme(next);
      } catch (err) {
        console.warn('[ThemeManager] Warehouse3D theme sync warning:', err);
      }
    }

    listeners.forEach(cb => {
      try {
        cb(next);
      } catch (err) {
        console.warn('[ThemeManager] Listener error:', err);
      }
    });

    return next;
  }

  const ThemeManager = {
    STORAGE_KEY,
    getTheme() {
      return currentTheme;
    },
    isDark() {
      return currentTheme === 'dark';
    },
    setTheme(theme) {
      return applyTheme(theme, true);
    },
    toggle() {
      return applyTheme(currentTheme === 'dark' ? 'light' : 'dark', true);
    },
    onChange(callback) {
      if (typeof callback === 'function') {
        listeners.add(callback);
        return () => listeners.delete(callback);
      }
      return () => {};
    },
    bindToggleButtons() {
      syncToggleButtons(currentTheme);
      document.querySelectorAll('[data-theme-toggle]').forEach(btn => {
        if (btn.dataset.themeBound === 'true') return;
        btn.dataset.themeBound = 'true';
        btn.addEventListener('click', () => ThemeManager.toggle());
      });
    },
    init() {
      applyTheme(currentTheme, false);
      this.bindToggleButtons();

      // Respond to OS theme changes only if user hasn't explicitly saved a preference
      try {
        const mq = window.matchMedia('(prefers-color-scheme: light)');
        const onSystemChange = (e) => {
          let hasSaved = false;
          try {
            hasSaved = VALID_THEMES.has(window.localStorage.getItem(STORAGE_KEY));
          } catch (_) {}
          if (!hasSaved) {
            applyTheme(e.matches ? 'light' : 'dark', false);
          }
        };
        if (mq.addEventListener) mq.addEventListener('change', onSystemChange);
      } catch (_) {}
    }
  };

  // Ensure data-theme attribute is immediately applied before DOM finishes painting
  document.documentElement.setAttribute('data-theme', currentTheme);
  document.documentElement.style.colorScheme = currentTheme;

  window.ThemeManager = ThemeManager;
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', () => ThemeManager.init());
  } else {
    ThemeManager.init();
  }
})();
