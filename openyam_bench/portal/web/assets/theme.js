// Applies the saved theme before first paint (CSP allows only same-origin scripts, no inline).
(function () {
  try {
    var t = localStorage.getItem("oy.theme");
    if (t === "light" || t === "dark") document.documentElement.setAttribute("data-theme", t);
  } catch (e) {
    /* storage unavailable: follow the system theme */
  }
})();
