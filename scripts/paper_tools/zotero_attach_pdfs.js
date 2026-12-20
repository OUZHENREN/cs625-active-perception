// Zotero Open-Access PDF 附件挂接与 9ZH947GV DOI 勘误器（Zotero 开启状态下运行）
//
// 用法
// ----
// 1. 先确保 Windows 临时目录存在 zotero_oa_pdfs/manifest.json（由仓库步骤生成）
// 2. Zotero → 工具(Tools) → 开发者(Developer) → Run JavaScript
// 3. 粘贴本文件全部内容并点 Run
//
// 去重：检查父条目是否已有 .pdf 附件，有则跳过；同时修复 9ZH947GV 误录的 DOI 与刊名。

const OA_MANIFEST_PATHS = [
  "C:\\Users\\l'z\\AppData\\Local\\Temp\\zotero_oa_pdfs\\manifest.json",
  "C:\\Users\\Public\\zotero_oa_pdfs\\manifest.json",
];

(async () => {
  let manifest = null, used = null;
  for (const p of OA_MANIFEST_PATHS) {
    try {
      const raw = await Zotero.File.getContentsAsync(p);
      manifest = JSON.parse(raw);
      used = p;
      break;
    } catch (e) { /* try next */ }
  }
  if (!manifest) {
    return "找不到 OA PDF 清单文件，请先从仓库复制 zotero_oa_pdfs/manifest.json 到 Windows 临时目录";
  }

  const libraryID = Zotero.Libraries.userLibraryID;
  let attached = 0, skipped = 0, missing = 0, fixed = 0;

  // 1) 勘误 9ZH947GV 的 DOI 与刊名（原 10.3390/app142411983 -> 10.3390/s26010093 / Sensors）
  const errataItem = Zotero.Items.getByLibraryAndKey(libraryID, "9ZH947GV");
  if (errataItem) {
    const oldDoi = errataItem.getField("DOI") || "";
    const oldPub = errataItem.getField("publicationTitle") || "";
    let changed = false;
    if (oldDoi === "10.3390/app142411983") {
      errataItem.setField("DOI", "10.3390/s26010093");
      errataItem.setField("date", "2026");
      errataItem.setField("volume", "26");
      errataItem.setField("issue", "1");
      errataItem.setField("pages", "93");
      changed = true;
    }
    if (oldPub === "Applied Sciences") {
      errataItem.setField("publicationTitle", "Sensors");
      changed = true;
    }
    if (changed) {
      await errataItem.saveTx();
      fixed++;
    }
  }

  // 2) 为已有 itemKey 的 OA PDF 条目挂接 PDF 附件
  for (const entry of manifest.attachments) {
    const item = Zotero.Items.getByLibraryAndKey(libraryID, entry.itemKey);
    if (!item) { missing++; continue; }
    const existing = item.getAttachments()
      .map(id => Zotero.Items.get(id))
      .find(att => att && att.attachmentContentType === "application/pdf");
    if (existing) { skipped++; continue; }
    await Zotero.Attachments.importFromFile({
      file: entry.windowsPath,
      parentItemID: item.id,
      title: entry.title || (entry.itemKey + ".pdf"),
    });
    attached++;
  }

  return `清单 ${used}\nattached ${attached}, skipped ${skipped}, missing ${missing}, doi_fixed ${fixed}`;
})();
