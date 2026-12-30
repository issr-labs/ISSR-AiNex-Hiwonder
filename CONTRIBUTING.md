# Contributing

ISSR AiNex accepts experiments, trained policies and fixes by pull request.

## An experiment

Copy `experiments/TEMPLATE/` to `experiments/NNN-short-name/`, using the next free number, and fill in
its `README.md`. Add a row to `experiments/README.md`.
It needs:

1. The question.
2. The method, and the command that reproduces the result, with versions and random seed.
3. The result, in numbers, including the trials that failed.
4. For a trained model: the weights, the training script and the evaluation script.

An ISSR maintainer runs the command before merging.

## Credit

You keep the copyright in your work. Your name goes on your experiment folder. People who use it
cite both your experiment and this repository.

## Licence of contributions

Code is contributed under Apache-2.0, and models, documents and data under CC BY 4.0.
Sign each commit (`git commit -s`) to certify the
[Developer Certificate of Origin](https://developercertificate.org).
Add third-party files only with their source and licence, and list them in `NOTICE`.
