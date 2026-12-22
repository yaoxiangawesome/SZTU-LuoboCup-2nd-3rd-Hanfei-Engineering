# Issue tracker：本地 Markdown

本仓库的 issue 和 spec 都以 markdown 文件的形式放在 `.scratch/` 下。

## 约定

- 每个功能一个目录：`.scratch/<feature-slug>/`
- spec 文件：`.scratch/<feature-slug>/spec.md`
- 实现 issue 一个 ticket 一个文件：`.scratch/<feature-slug>/issues/<NN>-<slug>.md`，从 `01` 开始编号，不要把所有 ticket 写进一个文件
- triage 状态记录在每个 issue 文件顶部的 `Status:` 行（角色字符串见 `triage-labels.md`）
- 评论和讨论记录追加到文件底部的 `## Comments` 标题下

## 当技能要求“发布到 issue tracker”时

在 `.scratch/<feature-slug>/` 下新建文件（目录不存在就创建）。

## 当技能要求“读取相关 ticket”时

读取对应路径的文件。用户通常会直接给出路径或 issue 编号。

## Wayfinding 操作

供 `/wayfinder` 使用。**map** 是一个文件，每个 ticket 对应一个 **child** 文件。

- **Map**：`.scratch/<effort>/map.md`（记录 Notes / Decisions-so-far / Fog）。
- **Child ticket**：`.scratch/<effort>/issues/NN-<slug>.md`，从 `01` 开始编号，问题写在正文里。`Type:` 行记录 ticket 类型（`research`/`prototype`/`grilling`/`task`）；`Status:` 行记录 `claimed`/`resolved`。
- **阻塞**：在文件顶部附近写 `Blocked by: NN, NN`。当它列出的每个文件都是 `resolved` 时，这个 ticket 才算解除阻塞。
- **Frontier**：扫描 `.scratch/<effort>/issues/`，找处于打开、未阻塞、未被认领状态的 ticket；编号最小的优先。
- **认领**：开始工作前把 `Status:` 设为 `claimed` 并保存。
- **解决**：在 `## Answer` 标题下追加答案，把 `Status:` 设为 `resolved`，然后把一段上下文指针（摘要 + 链接）追加到 `map.md` 的 Decisions-so-far 里。
