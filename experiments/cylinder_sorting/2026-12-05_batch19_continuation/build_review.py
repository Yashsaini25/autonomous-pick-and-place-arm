"""Build the current, evidence-linked Batch 19 presentation package."""
import argparse
from pathlib import Path
import shutil
import sys
import tarfile
from zipfile import ZipFile, ZIP_DEFLATED

from review_data import HERE, ORIGINAL, ROOT, RUN, write

PRESENTATION = HERE/'presentation'


def artifacts():
    PRESENTATION.mkdir(exist_ok=True)
    summary = write(PRESENTATION)
    original = ORIGINAL/'presentation'
    for name in ('batch19_samples.csv', 'workspace_feasibility.csv', 'workspace_feasibility.svg',
                 'controller_tracking.svg', 'mass_and_effort.svg'):
        shutil.copyfile(original/name,PRESENTATION/name)
    sys.path.insert(0,str(ORIGINAL))
    import make_figures as figures
    if (RUN/'configuration.json').is_file():
        shutil.copyfile(RUN/'configuration.json',PRESENTATION/'continuation_runtime.json')
    figures.ART=PRESENTATION
    figures.outcomes(summary)
    figures.timing()
    return summary


def package(path):
    # Keep repository-relative paths so readers can navigate between documents.
    paths = [ROOT/'PROJECT_STATUS.md',ROOT/'HANDOFF.md',
             HERE/'README.md',HERE/'REPORT.md',HERE/'DIAGNOSIS.md',
             HERE/'reconstruction_results.json',HERE/'reconstruction_evidence.tar.gz',
             HERE/'continuation_evidence.tar.gz',
             ORIGINAL/'REPORT.md', ORIGINAL/'presentation/METHODOLOGY.md',
             ORIGINAL/'presentation/runtime_configuration.json',
             ORIGINAL.parent/'2026-12-04_batch18e_continuation/REPORT.md',
             ORIGINAL.parent/'2026-12-03_batch18a/REPORT.md']
    paths.extend(sorted(p for p in PRESENTATION.iterdir() if p.is_file()))
    with ZipFile(path,'w',compression=ZIP_DEFLATED) as archive:
        archive.writestr('REVIEW_INDEX.md',
                         '# Batch 19 review package\n\n'
                         '[Current results, figures, manifest and demo]('
                         'experiments/cylinder_sorting/2026-12-05_batch19_continuation/README.md)\n\n'
                         '[Project status](PROJECT_STATUS.md) · [Handoff](HANDOFF.md)\n\n'
                         'Detailed trial records and terminal results are grouped under records/original and '
                         'records/operator_restart.\n')
        for source in paths:
            archive.write(source,source.relative_to(ROOT))
        with tarfile.open(ORIGINAL/'evidence.tar.gz') as previous:
            for number in range(1,10):
                for stem in ('trial','result'):
                    name = f'{stem}_{number:02}.json'
                    archive.writestr(f'records/original/{name}',previous.extractfile(f'run/{name}').read())
        for number in range(10,21):
            for stem in ('trial','result'):
                source = RUN/f'{stem}_{number:02}.json'
                if source.is_file():
                    archive.write(source,f'records/operator_restart/{source.name}')
    with ZipFile(path) as archive:
        if archive.testzip() is not None:
            raise RuntimeError('ZIP integrity verification failed')
        print(f'{len(archive.namelist())} entries verified in {path}')


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--zip',type=Path)
    args=parser.parse_args()
    artifacts()
    if args.zip:
        package(args.zip)
