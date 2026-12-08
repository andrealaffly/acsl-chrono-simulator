# ACSL Chrono AI reader material

Edition 1.7 · Controller portability, 5 December 2026

**[Download all four text files as one ZIP](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/ACSL_Chrono_AI_Handover.zip)** or use the files in this folder. The [Wiki instructions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/AI-Reader-and-Handover) explain the same workflow.

| File | What it contains |
|---|---|
| [ACSL_Chrono_Agent_Foundation.md](ACSL_Chrono_Agent_Foundation.md) | The conceptual foundation, terminology, conventions, and map to relevant evidence. Read this first. |
| [ACSL_Chrono_Wiki_Reader_Reference.md](ACSL_Chrono_Wiki_Reader_Reference.md) | All 53 Wiki content pages in one searchable Markdown document, retaining equations, examples, and source links. |
| [START-HERE-PROMPT.txt](START-HERE-PROMPT.txt) | A message to copy and complete with the reader's task. |
| README.md | These instructions. |

## How to use the files

1. Extract the handover ZIP if you downloaded it. Attach both reference Markdown files to the receiving assistant, or put them in its project or accessible workspace.
2. Copy `START-HERE-PROMPT.txt`, add your task, and include relevant inputs such as your operating system, revision, selected mission, or actual log.
3. Let the assistant choose its methods. If its context is limited, start with the foundation and retrieve only the required pages from the reference. Search for `BEGIN WIKI PAGE: <page-name>` or use its page index.

The two documents are portable Markdown. No particular AI provider, API, agent framework, or skill installation is required. They provide project reference material; the receiving assistant uses its own tools, permissions, and capabilities.

## Images and source scope

The four-file ZIP is a text package. Figures in the reference point to the Wiki's public image assets; they are not embedded. For offline visual work, provide the relevant image from the Wiki's `images/` directory. All 41 supplied Wiki images are included in the maintainer's full GitHub upload package.

The QUADM backstepping discussions cite revision `d8c90e6f41a02b87e8d07425aeece8f718d6a43e` and refer readers to Chapters 5 and 6. PID and PD fundamentals and architecture citations refer to simulator revision `a7cf465e78686add91bbebc5457bde4476af0fa6`. Earlier citations refer to `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`. The underlying documentation was supplied as a prepared snapshot on 28 November 2026. Edition 1.2 adds differentiator theory and architecture, expands Fundamentals to control and observation, and updates Reading material. A newer checkout or live Wiki may differ. The book and research papers are cited; their full manuscripts are not bundled. Internal audit and review records are not part of this reader package.

The controller-transfer additions use simulator `41dc8b09e2021092e33547b55f7c702fa54ffe35` and receiving flight-stack `60493176743d11c6d3ac034a22b61492efa8699e`. They are generic workflows illustrated by ordinary QUADM geometric MRAC, which is already present in both applications. The two-layer method page separately documents its simulator implementation; it does not claim a corresponding target port or new runtime result.

## Keeping the download synchronized

Maintain the individual documents and regenerate `ACSL_Chrono_AI_Handover.zip` whenever they change. That ZIP must contain exactly `README.md`, `START-HERE-PROMPT.txt`, `ACSL_Chrono_Agent_Foundation.md`, and `ACSL_Chrono_Wiki_Reader_Reference.md` at its root. When the Wiki changes, update the corresponding reader-reference sections and edition information as well.
