<!--
Author: Vinicius Trindade
Date: Nov 17, 2026
Purpose: State the contributor rules for coding assistants and collaborators.
-->

# Instructions for contributors and coding assistants

Read [the original coding skill](.agents/skills/escrita-de-codigo/SKILL.md) before writing, changing, reviewing, or documenting code. It is the authoritative source for the coding workflow. The rules below make it usable from a fresh clone and clarify author identity for both contributors.

## Language and authorship

- Discuss work with Vinicius in Portuguese. Write the README, documentation, code, comments, and task updates in English.
- The author of a new file is the person responsible for that change. Use `Vinicius Trindade` for Vinicius's work and `Gustavo Ferreira Dias` for Gustavo's work. Do not sign Gustavo's work as Vinicius's.
- Every new source file needs a header with its author, actual creation date in `Mon DD, YYYY` format, and purpose. Every function needs Doxygen documentation. In Python, use a function docstring with `@author`, `@date`, `@brief`, `@param` for each parameter, and `@return` when there is a result.
- Keep comments short and about the current code. Do not include conversation history, agent names, or long design explanations in code comments.
- Mark any necessary change to third-party code with the responsible contributor's full name, the project name, the date, and a short description.

## Workflow

- Use one agent to implement each code change and another agent to review and test it. The implementer addresses the review before moving on.
- For a decision about a research method, use a separate source review. Give the reviewer the project's goals and constraints, and cite the source section and page supporting a proposed method.
- Obtain explicit approval from Vinicius before changing an agreed design, algorithm, or behavior. Small implementation details within the agreed plan may proceed.
- Give the origin of every numeric default or threshold. Use a measurement, a checked reference, or an explicit convention or hardware limit.
- Do not leave debug prints, temporary experiments, dead code, or generated results in the repository.
- Inspect files before deleting them and obtain Vinicius's confirmation. Ask whether unused code should be deleted or commented out.
- Do not commit, push, or rewrite history unless Vinicius asks. Do not add co-author or AI attribution to commits.

## Code and repository layout

- Give each file one responsibility and a descriptive name. Keep components separate and reusable.
- Follow PEP 8 in Python. Prefer clear names over paper symbols or opaque abbreviations.
- Keep defaults configurable, including the drone count. Record their origins.
- Place repeatable metric calculations in separate scripts with shared utilities in a common module when that structure is needed.
- Keep generated experiments and local environments out of Git. Keep reusable tools in the project and make their location known.
- Do not modify code used by a running simulation. Run heavy jobs one at a time and protect risky runs with a timeout.

## Documentation and review

- Keep the README in English. Describe what the code does, the repository structure, setup, and how to run it. Keep progress and planned work in [`tasks.md`](tasks.md).
- Update the README when code or run commands change. Update the task list after verifying each milestone.
- Review all changed files against the original skill before handing over the work. For a refactor, compare outputs before and after with the same conditions.
